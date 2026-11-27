"""Ejemplo 0.1 — Comprobar los requisitos del sistema.

Este script responde a una pregunta: «¿mi máquina puede seguir el tutorial?».
Hace cinco comprobaciones y compara el resultado con las versiones congeladas
en ``versions.yaml`` (raíz del repositorio):

    ubuntu  → la distribución es Ubuntu 26.04 (resolute).
    ros     → ROS 2 Rolling está instalado por apt en /opt/ros/rolling.
    opengl  → se puede cargar libGL y hay pantalla (para el visor interactivo).
    gpu     → hay una GPU con driver cargado (NVIDIA o Intel/AMD con Mesa).
    egl     → se puede crear un contexto OpenGL SIN ventana (EGL ≥ 1.4)
              sobre la GPU, como hace MuJoCo con MUJOCO_GL=egl.

Es un ejemplo **sin ROS**: no hace falta ``source`` de ROS ni colcon. Ni
siquiera necesita el entorno virtual, salvo por ``pyyaml``, que el python3
de Ubuntu ya trae. Así puede ejecutarse ANTES de instalar nada más.

Uso:
    python3 comprobar_requisitos.py
    python3 comprobar_requisitos.py --sin-color

Código de salida: 0 si todo está en verde (OK o AVISO), 1 si algo falla.
"""
import argparse
import ctypes          # para cargar librerías C (libGL, libEGL) sin compilar nada
import os
import shutil
import subprocess
import sys
from pathlib import Path

from resultado import AVISO, FALLO, OK, Resultado, imprimir, todo_en_verde
from versiones import cargar

# Versión mínima de EGL. 1.4 es la que permite contextos OpenGL de escritorio
# (no solo OpenGL ES), que es lo que pide MuJoCo para renderizar.
EGL_MINIMA = (1, 4)


# ---------------------------------------------------------------------------
# 1. Distribución: /etc/os-release
# ---------------------------------------------------------------------------
# Todas las distribuciones modernas describen su versión en /etc/os-release,
# un fichero de texto con líneas CLAVE=valor. Nos interesan tres claves:
#   ID=ubuntu   VERSION_ID="26.04"   VERSION_CODENAME=resolute

def leer_os_release(ruta: Path = Path("/etc/os-release")) -> dict[str, str]:
    """Convierte /etc/os-release en un diccionario {CLAVE: valor}.

    Los valores pueden venir entre comillas; se las quitamos.
    """
    datos = {}
    for linea in ruta.read_text().splitlines():
        if "=" in linea and not linea.startswith("#"):
            clave, valor = linea.split("=", 1)
            datos[clave] = valor.strip().strip('"')
    return datos


def comprobar_ubuntu(esperada: dict, ruta: Path = Path("/etc/os-release")) -> Resultado:
    """Comprueba que la distribución coincide con ``plataforma`` de versions.yaml.

    ``esperada`` es la sección ``plataforma`` del YAML; usamos sus claves
    ``ubuntu`` (p. ej. "26.04") y ``ubuntu_codename`` (p. ej. "resolute").
    """
    osr = leer_os_release(ruta)
    version, codigo = osr.get("VERSION_ID", "?"), osr.get("VERSION_CODENAME", "?")
    detalle = f"{osr.get('PRETTY_NAME', '?')} ({codigo})"
    if osr.get("ID") != "ubuntu":
        return Resultado("ubuntu", FALLO, f"{detalle}: el tutorial solo soporta Ubuntu")
    if version != esperada["ubuntu"] or codigo != esperada["ubuntu_codename"]:
        return Resultado("ubuntu", FALLO,
                         f"{detalle}: se esperaba {esperada['ubuntu']} "
                         f"({esperada['ubuntu_codename']})")
    # WSL2 se detecta porque el kernel de Microsoft lo indica en /proc/version.
    if "microsoft" in Path("/proc/version").read_text().lower():
        return Resultado("ubuntu", AVISO, f"{detalle} en WSL2: no soportado oficialmente")
    return Resultado("ubuntu", OK, detalle)


# ---------------------------------------------------------------------------
# 2. ROS 2: ficheros en /opt/ros/<distro>
# ---------------------------------------------------------------------------
# La instalación apt de ROS 2 deja todo en /opt/ros/<distro>. Para saber si
# está instalado NO hace falta hacer `source`: basta con mirar que existen el
# script de entorno (setup.bash) y el comando ros2.

def comprobar_ros(esperada: dict, raiz: Path = Path("/opt/ros")) -> Resultado:
    """Comprueba que ROS 2 ``esperada['ros_distro']`` está instalado en ``raiz``."""
    distro = esperada["ros_distro"]
    base = raiz / distro
    if not (base / "setup.bash").exists():
        # Si hay otra distro instalada (p. ej. jazzy), lo decimos: es un error típico.
        otras = sorted(p.name for p in raiz.iterdir()) if raiz.exists() else []
        return Resultado("ros", FALLO, f"no existe {base}/setup.bash"
                         + (f" (hay: {', '.join(otras)})" if otras else ""))
    if not (base / "bin" / "ros2").exists():
        return Resultado("ros", FALLO, f"{base} sin el comando ros2 (¿instalación parcial?)")
    return Resultado("ros", OK, f"ROS 2 {distro} instalado en {base}")


# ---------------------------------------------------------------------------
# 3. OpenGL con pantalla (visor interactivo)
# ---------------------------------------------------------------------------
# El visor de MuJoCo abre una ventana con GLFW, que necesita libGL y un
# servidor gráfico. El servidor se anuncia con WAYLAND_DISPLAY (Wayland) o
# DISPLAY (X11). Sin pantalla aún se puede trabajar, pero solo en headless.

def comprobar_opengl(entorno=os.environ) -> Resultado:
    """Comprueba que libGL se carga y que hay una pantalla disponible."""
    try:
        ctypes.CDLL("libGL.so.1")          # si falla, faltan los drivers OpenGL
    except OSError:
        return Resultado("opengl", FALLO, "no se puede cargar libGL.so.1 (¿drivers?)")
    pantalla = entorno.get("WAYLAND_DISPLAY") or entorno.get("DISPLAY")
    if not pantalla:
        return Resultado("opengl", AVISO,
                         "libGL OK pero sin pantalla: solo podrás usar modo headless")
    return Resultado("opengl", OK, f"libGL.so.1 cargada, pantalla '{pantalla}'")


# ---------------------------------------------------------------------------
# 4. GPU con driver
# ---------------------------------------------------------------------------
# - NVIDIA: el driver propietario instala `nvidia-smi`, que informa del nombre
#   de la GPU y de la versión del driver.
# - Intel/AMD: usan Mesa, que crea un "render node" /dev/dri/renderD128 (o 129…)
#   por cada GPU. Si existe, hay GPU utilizable para render sin pantalla.

def comprobar_gpu() -> Resultado:
    """Detecta una GPU NVIDIA (nvidia-smi) o un render node de Mesa."""
    if shutil.which("nvidia-smi"):
        r = subprocess.run(["nvidia-smi", "--query-gpu=name,driver_version",
                            "--format=csv,noheader"], capture_output=True, text=True)
        if r.returncode == 0 and r.stdout.strip():
            # Salida: "NVIDIA GeForce RTX 4070 Laptop GPU, 580.178.04"
            nombre, driver = (x.strip() for x in r.stdout.splitlines()[0].split(","))
            return Resultado("gpu", OK, f"{nombre}, driver {driver}")
    nodos = sorted(Path("/dev/dri").glob("renderD*")) if Path("/dev/dri").exists() else []
    if nodos:
        return Resultado("gpu", OK, f"render node {nodos[0]} (Mesa)")
    return Resultado("gpu", FALLO, "ni nvidia-smi ni /dev/dri/renderD*: revisa los drivers")


# ---------------------------------------------------------------------------
# 5. EGL: OpenGL sin ventana (render offscreen)
# ---------------------------------------------------------------------------
# EGL permite crear un contexto OpenGL sin servidor gráfico. MuJoCo lo usa con
# MUJOCO_GL=egl para renderizar cámaras en tests y en servidores sin pantalla.
#
# Hacemos lo MISMO que MuJoCo (mujoco/egl/__init__.py): abrir EGL directamente
# sobre un dispositivo GPU ("platform device"), sin pasar por X11 ni Wayland.
# Así el resultado no depende de DISPLAY, que en headless puede no existir.
#
# API C que llamamos con ctypes (EGL/egl.h y EGL/eglext.h):
#   void *eglGetProcAddress(const char *nombre);          → puntero a función
#   EGLBoolean eglQueryDevicesEXT(EGLint max, EGLDeviceEXT *disp, EGLint *n);
#   EGLDisplay eglGetPlatformDisplayEXT(EGLenum plataforma, void *nativo,
#                                       const EGLint *atributos);
#   EGLBoolean eglInitialize(EGLDisplay dpy, EGLint *major, EGLint *minor);
#   const char *eglQueryString(EGLDisplay dpy, EGLint name);

EGL_PLATFORM_DEVICE_EXT = 0x313F   # constantes de EGL/eglext.h y EGL/egl.h
EGL_VENDOR = 0x3053


def cumple_version_egl(version: tuple[int, int], minima=EGL_MINIMA) -> bool:
    """True si ``version`` ≥ ``minima``.

    Python compara tuplas elemento a elemento: (1, 5) ≥ (1, 4) y (2, 0) ≥ (1, 4).
    """
    return tuple(version) >= tuple(minima)


def _extension(egl, nombre: str, restype, *argtypes):
    """Obtiene una función de extensión EGL como función Python (o None).

    Las extensiones (sufijo EXT) no se exportan como símbolos normales de la
    librería: hay que pedir su dirección con eglGetProcAddress y "darle tipo"
    con ctypes.CFUNCTYPE(tipo_retorno, *tipos_argumentos).
    """
    direccion = egl.eglGetProcAddress(nombre.encode())
    return ctypes.CFUNCTYPE(restype, *argtypes)(direccion) if direccion else None


def comprobar_egl() -> Resultado:
    """Inicializa EGL sobre la primera GPU disponible y comprueba su versión."""
    try:
        egl = ctypes.CDLL("libEGL.so.1")
    except OSError:
        return Resultado("egl", FALLO, "no se puede cargar libEGL.so.1")

    # ctypes no conoce las firmas de C: hay que declararlas. Sin esto, los
    # punteros de 64 bits se truncarían a int de 32 bits.
    egl.eglGetProcAddress.restype = ctypes.c_void_p
    egl.eglGetProcAddress.argtypes = [ctypes.c_char_p]
    egl.eglInitialize.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_int),
                                  ctypes.POINTER(ctypes.c_int)]
    egl.eglQueryString.restype = ctypes.c_char_p
    egl.eglQueryString.argtypes = [ctypes.c_void_p, ctypes.c_int]

    consultar_dispositivos = _extension(
        egl, "eglQueryDevicesEXT", ctypes.c_uint,
        ctypes.c_int, ctypes.POINTER(ctypes.c_void_p), ctypes.POINTER(ctypes.c_int))
    display_de_plataforma = _extension(
        egl, "eglGetPlatformDisplayEXT", ctypes.c_void_p,
        ctypes.c_uint, ctypes.c_void_p, ctypes.c_void_p)
    if not consultar_dispositivos or not display_de_plataforma:
        return Resultado("egl", FALLO, "el driver no ofrece EGL_EXT_platform_device "
                         "(MuJoCo lo necesita para MUJOCO_GL=egl)")

    # 1. Lista de dispositivos EGL (normalmente uno por GPU).
    dispositivos = (ctypes.c_void_p * 8)()
    n = ctypes.c_int()
    if not consultar_dispositivos(8, dispositivos, ctypes.byref(n)) or n.value == 0:
        return Resultado("egl", FALLO, "EGL no encuentra ningún dispositivo")

    # 2. Probar los dispositivos en orden hasta que uno se inicialice.
    for i in range(n.value):
        pantalla = display_de_plataforma(EGL_PLATFORM_DEVICE_EXT, dispositivos[i], None)
        mayor, menor = ctypes.c_int(), ctypes.c_int()    # eglInitialize los rellena
        if pantalla and egl.eglInitialize(pantalla, ctypes.byref(mayor), ctypes.byref(menor)):
            break
    else:
        return Resultado("egl", FALLO, f"eglInitialize falló en los {n.value} dispositivos")

    # 3. Versión y fabricante del driver.
    version = (mayor.value, menor.value)
    fabricante = (egl.eglQueryString(pantalla, EGL_VENDOR) or b"?").decode()
    texto = f"EGL {version[0]}.{version[1]} ({fabricante}, dispositivo {i})"
    if not cumple_version_egl(version):
        return Resultado("egl", FALLO, f"{texto} < {EGL_MINIMA[0]}.{EGL_MINIMA[1]}")
    return Resultado("egl", OK, texto)


# ---------------------------------------------------------------------------
# Programa principal
# ---------------------------------------------------------------------------

def todas_las_comprobaciones(plataforma: dict) -> list[Resultado]:
    """Ejecuta las cinco comprobaciones en orden."""
    return [comprobar_ubuntu(plataforma), comprobar_ros(plataforma),
            comprobar_opengl(), comprobar_gpu(), comprobar_egl()]


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Requisitos del tutorial (ejemplo 0.1)")
    parser.add_argument("--sin-color", action="store_true",
                        help="no usar colores ANSI (útil al redirigir a un fichero)")
    args = parser.parse_args(argv)

    plataforma = cargar()["plataforma"]       # sección 'plataforma' de versions.yaml
    resultados = todas_las_comprobaciones(plataforma)
    # Solo coloreamos si la salida es un terminal (no al redirigir a un fichero).
    imprimir(resultados, color=not args.sin_color and sys.stdout.isatty())
    verde = todo_en_verde(resultados)
    print("RESULTADO: VERDE" if verde else "RESULTADO: ROJO")
    return 0 if verde else 1


if __name__ == "__main__":
    sys.exit(main())
