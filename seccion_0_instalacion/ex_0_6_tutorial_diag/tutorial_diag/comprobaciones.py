"""Comprobaciones del diagnóstico de la sección 0.

Cada función pública corresponde a una sección del informe y devuelve una
lista de ``Resultado``. Ninguna instala ni modifica nada: solo lee ficheros,
consulta dpkg/colcon/ros2 o ejecuta programas de los ejemplos.

Las funciones "puras" (sin efectos, solo texto → números) están separadas al
principio para poder probarlas con pytest.
"""
import importlib.metadata
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

from tutorial_diag.resultado import AVISO, FALLO, OK, Resultado

# Paquetes colcon de la sección 0 (C++ o Python con ROS).
PAQUETES_COLCON = ["tutorial_versions", "ex_0_2_paquetes_apt", "ex_0_4_hola_mujoco",
                   "ex_0_5_ros2_control_fuente", "tutorial_diag"]
# Ejemplos Python SIN ROS: carpetas con pytest.ini, sin colcon (ruta relativa al repo).
EJEMPLOS_PYTHON = ["seccion_0_instalacion/ex_0_1_requisitos",
                     "seccion_0_instalacion/ex_0_3_entorno_python"]
# Clave en versions.yaml (sección ros_apt) → nombre del paquete .deb.
APT = {"mujoco_vendor": "ros-{distro}-mujoco-vendor",
       "mujoco_ros2_control": "ros-{distro}-mujoco-ros2-control"}


def _ejecutar(cmd: list[str], timeout: float = 60, **kw) -> subprocess.CompletedProcess:
    """subprocess.run que nunca lanza excepción: devuelve código 127 si el
    programa no existe o tarda más de ``timeout`` segundos."""
    try:
        return subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, **kw)
    except (FileNotFoundError, subprocess.TimeoutExpired) as e:
        return subprocess.CompletedProcess(cmd, 127, "", str(e))


# ---------------------------------------------------------------- utilidades puras
def version_apt_coincide(version_deb: str, esperada: str) -> bool:
    """'0.1.2-2resolute.20261106.001128' coincide con '0.1.2' (versión upstream)."""
    return version_deb.split("-", 1)[0] == esperada


def resumen_test_result(texto: str) -> tuple[int, int] | None:
    """(tests, fallos+errores) de la línea 'Summary:' de colcon test-result."""
    m = re.search(r"Summary: (\d+) tests?, (\d+) errors?, (\d+) failures?", texto)
    return (int(m.group(1)), int(m.group(2)) + int(m.group(3))) if m else None


# ---------------------------------------------------------------- sistema
def comprobar_rmw(actual: str | None, esperado: str, instalado: bool) -> Resultado:
    """RMW_IMPLEMENTATION frente al de versions.yaml (plataforma.rmw).

    Sin la variable, ROS usa su RMW por defecto (Fast DDS en Rolling), que NO es
    con el que se ha validado el tutorial: es un FALLO, no un aviso.
    """
    paquete = "ros-rolling-" + esperado.replace("_", "-")
    if not instalado:
        return Resultado("Sistema", "RMW", FALLO, f"{esperado} no instalado: sudo apt install {paquete}")
    if actual != esperado:
        return Resultado("Sistema", "RMW", FALLO,
                         f"RMW_IMPLEMENTATION={actual or '(sin definir: Fast DDS)'}; "
                         f"export RMW_IMPLEMENTATION={esperado}")
    return Resultado("Sistema", "RMW", OK, f"RMW_IMPLEMENTATION={actual}")


def sistema(v: dict) -> list[Resultado]:
    """Ubuntu, ROS y RMW de versions.yaml, GPU y pantalla."""
    s = "Sistema"
    osr = dict(re.findall(r'^(\w+)="?([^"\n]*)"?$', Path("/etc/os-release").read_text(), re.M))
    ok_os = osr.get("VERSION_ID") == v["plataforma"]["ubuntu"]
    res = [Resultado(s, "Ubuntu", OK if ok_os else FALLO,
                     f"{osr.get('PRETTY_NAME')} (esperado {v['plataforma']['ubuntu']})")]
    distro = os.environ.get("ROS_DISTRO")
    res.append(Resultado(s, "ROS 2", OK if distro == v["plataforma"]["ros_distro"] else FALLO,
                         f"ROS_DISTRO={distro} (esperado {v['plataforma']['ros_distro']})"))
    rmw = v["plataforma"]["rmw"]
    libreria = Path("/opt/ros") / v["plataforma"]["ros_distro"] / "lib" / f"lib{rmw}.so"
    res.append(comprobar_rmw(os.environ.get("RMW_IMPLEMENTATION"), rmw, libreria.exists()))
    r = _ejecutar(["nvidia-smi", "--query-gpu=name,driver_version", "--format=csv,noheader"])
    if r.returncode == 0:
        res.append(Resultado(s, "GPU", OK, r.stdout.strip().splitlines()[0]))
    elif list(Path("/dev/dri").glob("renderD*")):
        res.append(Resultado(s, "GPU", OK, "GPU con Mesa (/dev/dri/renderD*)"))
    else:
        res.append(Resultado(s, "GPU", AVISO, "sin GPU detectada: render por software"))
    pantalla = os.environ.get("WAYLAND_DISPLAY") or os.environ.get("DISPLAY")
    res.append(Resultado(s, "Pantalla", OK if pantalla else AVISO,
                         pantalla or "sin pantalla: solo modo headless"))
    return res


# ---------------------------------------------------------------- paquetes apt
def paquetes_apt(v: dict) -> list[Resultado]:
    """Versión de los .deb de MuJoCo para ROS (dpkg-query) y aviso si hay libmujoco-dev."""
    s = "Paquetes apt"
    distro = v["plataforma"]["ros_distro"]
    res = []
    for clave, plantilla in APT.items():
        deb = plantilla.format(distro=distro)
        r = _ejecutar(["dpkg-query", "-W", "-f=${Version}", deb])
        esperada = v["ros_apt"][clave]
        if r.returncode != 0:
            res.append(Resultado(s, deb, FALLO, "no instalado (ver ejemplo 0.2)"))
        else:
            res.append(Resultado(s, deb, OK if version_apt_coincide(r.stdout, esperada) else
                                 AVISO, f"{r.stdout} (congelada {esperada})"))
    r = _ejecutar(["dpkg-query", "-W", "-f=${Status} ${Version}", "libmujoco-dev"])
    if r.returncode == 0 and "installed" in r.stdout:
        res.append(Resultado(s, "libmujoco-dev", AVISO,
                             f"instalado ({r.stdout.split()[-1]}): segunda copia de MuJoCo, "
                             "ver FAQ"))
    return res


# ---------------------------------------------------------------- python
def entorno_python(v: dict) -> list[Resultado]:
    """venv activo con --system-site-packages, rclpy y versiones pip exactas."""
    s = "Python"
    en_venv = sys.prefix != sys.base_prefix
    res = [Resultado(s, "venv", OK if en_venv else FALLO,
                     sys.prefix if en_venv else "no hay venv activo (ejemplo 0.3)")]
    cfg = Path(sys.prefix) / "pyvenv.cfg"
    sys_site = cfg.exists() and "include-system-site-packages = true" in cfg.read_text()
    if en_venv:
        res.append(Resultado(s, "--system-site-packages", OK if sys_site else FALLO,
                             str(cfg)))
    try:
        import rclpy  # noqa: F401
        res.append(Resultado(s, "rclpy", OK, "importable"))
    except ImportError:
        res.append(Resultado(s, "rclpy", FALLO, "no importable desde este Python"))
    for paquete, esperada in v["pip"].items():
        try:
            instalada = importlib.metadata.version(paquete)
        except importlib.metadata.PackageNotFoundError:
            res.append(Resultado(s, f"pip {paquete}", FALLO, "no instalado"))
            continue
        res.append(Resultado(s, f"pip {paquete}", OK if instalada == esperada else FALLO,
                             f"{instalada} (congelada {esperada})"))
    return res


# ---------------------------------------------------------------- mujoco
def mujoco_versiones(v: dict) -> list[Resultado]:
    """Versión C real: la que imprime el ejecutable C++ del ejemplo 0.4.

    Ejecutar un binario enlazado con mujoco::mujoco es la forma más fiable de
    saber qué libmujoco carga realmente el lado C++.
    """
    s = "MuJoCo"
    r = _ejecutar(["ros2", "run", "ex_0_4_hola_mujoco", "hola_mujoco"])
    m = re.search(r"MuJoCo librería\s*:\s*(\S+)", r.stdout)
    v_c = m.group(1) if m else None
    esperada = v["mujoco"]["c"]
    res = [Resultado(s, "C (mujoco_vendor)", OK if v_c == esperada else FALLO,
                     f"{v_c} (congelada {esperada})" if v_c else
                     "no se pudo ejecutar hola_mujoco (ejemplo 0.4)")]
    try:
        import mujoco
        v_py = mujoco.__version__
        res.append(Resultado(s, "Python == C", OK if v_py == v_c else FALLO,
                             f"Python {v_py} / C {v_c}"))
    except ImportError:
        res.append(Resultado(s, "Python == C", FALLO, "mujoco no importable"))
    return res


def render_offscreen() -> list[Resultado]:
    """Renderiza un fotograma con EGL en un proceso aparte (MUJOCO_GL=egl).

    Proceso aparte: si el driver falla o se cuelga, no arrastra al diagnóstico.
    """
    codigo = ("import mujoco;m=mujoco.MjModel.from_xml_string('<mujoco><worldbody>"
              "<geom type=\"sphere\" size=\".1\"/></worldbody></mujoco>');"
              "r=mujoco.Renderer(m,64,64);r.update_scene(mujoco.MjData(m));"
              "print(r.render().shape)")
    r = _ejecutar([sys.executable, "-c", codigo], env={**os.environ, "MUJOCO_GL": "egl"})
    return [Resultado("MuJoCo", "render EGL", OK if r.returncode == 0 else FALLO,
                      "fotograma 64x64 renderizado" if r.returncode == 0 else
                      r.stderr.strip().splitlines()[-1] if r.stderr.strip() else "error")]


# ---------------------------------------------------------------- workspace
def workspace(ws: Path) -> list[Resultado]:
    """Paquetes de la sección 0 instalados y mujoco_ros2_control desde fuente en Release."""
    from ament_index_python.packages import PackageNotFoundError, get_package_prefix

    s = "Workspace"
    res = []
    faltan = []
    for p in PAQUETES_COLCON:
        try:
            get_package_prefix(p)
        except PackageNotFoundError:
            faltan.append(p)
    res.append(Resultado(s, "paquetes colcon sección 0", FALLO if faltan else OK,
                         "faltan: " + ", ".join(faltan) if faltan else
                         f"{len(PAQUETES_COLCON)} paquetes instalados"))
    try:
        prefijo = Path(get_package_prefix("mujoco_ros2_control"))
        desde_fuente = str(prefijo).startswith(str(ws / "install"))
        cache = ws / "build" / "mujoco_ros2_control" / "CMakeCache.txt"
        release = cache.exists() and "CMAKE_BUILD_TYPE:STRING=Release" in cache.read_text()
        estado = OK if desde_fuente and release else FALLO
        res.append(Resultado(s, "mujoco_ros2_control fuente", estado,
                             f"{prefijo}, {'Release' if release else 'NO Release'}"
                             if desde_fuente else f"se usa {prefijo} (ejemplo 0.5)"))
    except PackageNotFoundError:
        res.append(Resultado(s, "mujoco_ros2_control fuente", FALLO, "no encontrado"))
    return res


def resumen_pytest(texto: str) -> tuple[int, int] | None:
    """(tests, fallos+errores) de la última línea de `pytest -q`.

    "3 failed, 4 passed in 0.2s" -> (7, 3);  "9 passed in 0.5s" -> (9, 0)
    """
    cuenta = {k: int(n) for n, k in re.findall(r"(\d+) (passed|failed|error|errors|skipped)",
                                                 texto)}
    if not cuenta:
        return None
    malos = cuenta.get("failed", 0) + cuenta.get("error", 0) + cuenta.get("errors", 0)
    return sum(cuenta.values()), malos


def entorno_sin_ros() -> dict[str, str]:
    """Entorno mínimo: el del venv actual sin ninguna variable de ROS.

    Hereda solo la pantalla, ``TUTORIAL_SOLO_HEADLESS`` (el CI omite los tests
    solo_local) y las variables de Mesa para EGL por software.
    """
    venv_bin = str(Path(sys.prefix) / "bin")
    heredadas = ("DISPLAY", "XAUTHORITY", "WAYLAND_DISPLAY", "XDG_RUNTIME_DIR",
                 "TUTORIAL_SOLO_HEADLESS", "__EGL_VENDOR_LIBRARY_FILENAMES",
                 "LIBGL_ALWAYS_SOFTWARE")
    return {"HOME": os.environ.get("HOME", ""), "PATH": f"{venv_bin}:/usr/bin:/bin",
            "VIRTUAL_ENV": sys.prefix, "MUJOCO_GL": "egl",
            **{k: os.environ[k] for k in heredadas if k in os.environ}}


def tests_python(raiz_tutorial: Path) -> list[Resultado]:
    """Ejecuta pytest de los ejemplos Python sin ROS, en un entorno SIN ROS.

    Así se comprueba de verdad que esos ejemplos no dependen de ROS.
    """
    s = "Ejemplos Python sin ROS (pytest)"
    res = []
    for rel in EJEMPLOS_PYTHON:
        carpeta = raiz_tutorial / rel
        if not carpeta.exists():
            res.append(Resultado(s, Path(rel).name, FALLO, f"no existe {carpeta}"))
            continue
        r = _ejecutar([sys.executable, "-m", "pytest", "-q", "-p", "no:cacheprovider"],
                      timeout=180, cwd=carpeta, env=entorno_sin_ros())
        resumen = resumen_pytest(r.stdout.strip().splitlines()[-1] if r.stdout.strip() else "")
        if resumen is None:
            res.append(Resultado(s, Path(rel).name, FALLO,
                                 "pytest no se pudo ejecutar sin ROS: "
                                 + (r.stdout + r.stderr).strip()[-150:]))
        else:
            n, malos = resumen
            res.append(Resultado(s, Path(rel).name, OK if malos == 0 else FALLO,
                                 f"{n} tests, {malos} con fallo"))
    return res


def tests_colcon(ws: Path) -> list[Resultado]:
    """Resultados de `colcon test` YA ejecutados en cada paquete (no los relanza:
    algunos tardan minutos)."""
    s = "Paquetes colcon (colcon test)"
    res = []
    for p in PAQUETES_COLCON:
        base = ws / "build" / p
        r = _ejecutar([sys.executable, "-m", "colcon", "test-result", "--test-result-base",
                       str(base)], cwd=ws)
        resumen = resumen_test_result(r.stdout) if base.exists() else None
        if resumen is None:
            res.append(Resultado(s, p, AVISO, "sin resultados: colcon test --packages-select "
                                 + p))
        else:
            n, malos = resumen
            res.append(Resultado(s, p, OK if malos == 0 else FALLO,
                                 f"{n} tests, {malos} con fallo"))
    return res


# ---------------------------------------------------------------- simulación ROS
def simulacion_headless(dominio: int = 99, timeout: float = 40.0) -> list[Resultado]:
    """Arranca la demo PID headless y espera un /joint_states.

    Usa un ROS_DOMAIN_ID propio (99) y descubrimiento solo local para no
    interferir con otros robots. El launch se arranca en su propio grupo de
    procesos (start_new_session) para poder pararlo entero al final.
    """
    s = "ROS + MuJoCo"
    env = {**os.environ, "ROS_DOMAIN_ID": str(dominio),
           "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
    lanz = subprocess.Popen(["ros2", "launch", "mujoco_ros2_control_demos",
                             "03_pid_control.launch.py", "headless:=true"], env=env,
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                            start_new_session=True)
    t0 = time.monotonic()
    try:
        # Con el tipo explícito, `echo` se suscribe y ESPERA. Sin él, pregunta el tipo
        # al daemon de ros2 y, si el topic aún no existe, termina al instante con
        # "Could not determine the type" (ver docs/FAQ.md).
        r = _ejecutar(["ros2", "topic", "echo", "--once", "/joint_states",
                       "sensor_msgs/msg/JointState"], timeout=timeout, env=env)
        ok = r.returncode == 0 and "joint1" in r.stdout
        if ok:
            detalle = f"/joint_states recibido en {time.monotonic() - t0:.1f} s"
        elif r.returncode == 127:
            detalle = f"sin /joint_states en {timeout:.0f} s"
        else:
            detalle = "ros2 topic echo falló: " + (r.stderr or r.stdout).strip()[-150:]
        return [Resultado(s, "demo PID headless", OK if ok else FALLO, detalle)]
    finally:
        os.killpg(lanz.pid, 2)  # SIGINT a todo el grupo del launch
        try:
            lanz.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(lanz.pid, 9)


def herramientas() -> list[Resultado]:
    """Comandos imprescindibles en el PATH."""
    return [Resultado("Sistema", h, OK if shutil.which(h) else FALLO,
                      shutil.which(h) or "no está en el PATH") for h in ("ros2", "git")]
