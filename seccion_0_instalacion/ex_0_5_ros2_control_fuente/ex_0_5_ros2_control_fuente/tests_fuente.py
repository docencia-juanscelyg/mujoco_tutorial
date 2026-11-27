"""Ejemplo 0.5 — Ejecutar y resumir los tests de mujoco_ros2_control.

Qué hace:
  1. Lista los paquetes de ``<ws>/src/Thirdparty`` con ``colcon list``.
  2. Ejecuta sus tests con ``colcon test`` (se omite con ``--sin-ejecutar``).
  3. Suma las líneas ``Summary:`` de ``colcon test-result`` de cada paquete e
     imprime:
         OK tests=<N> fallos=0                       → código 0
         FALLO tests=<N> fallos=<F> errores=<E>      → código 1
     N = 0 también es FALLO: significa que no se ejecutó ningún test.
  Con ``TUTORIAL_SOLO_HEADLESS=1`` (sin GPU, como en el CI) se omiten los tests de
  terceros que necesitan render OpenGL real (``TESTS_CON_RENDER``), igual que los
  tests ``solo_local`` del tutorial.
  4. Si hay fallos, dice qué ficheros de resultados los tienen y muestra el
     detalle (``colcon test-result --verbose``) de esos paquetes.

Uso (con ROS, el venv y el workspace cargados):
    ros2 run ex_0_5_ros2_control_fuente tests_fuente                 # 2-3 min
    ros2 run ex_0_5_ros2_control_fuente tests_fuente --sin-ejecutar  # solo resumir
"""
import argparse
import os
import re
import subprocess
import sys
from pathlib import Path

from ex_0_5_ros2_control_fuente.espacio_trabajo import ruta_thirdparty, ruta_ws


# Tests de src/Thirdparty que necesitan render OpenGL con GPU: con EGL por software
# (Mesa llvmpipe) el plugin de cámara de mujoco_ros2_control no obtiene framebuffer.
TESTS_CON_RENDER = ("test_camera_plugin",)


def colcon(ws: Path, *args: str) -> subprocess.CompletedProcess:
    """Ejecuta ``python -m colcon <args>`` en la raíz del workspace."""
    return subprocess.run([sys.executable, "-m", "colcon", *args], cwd=ws,
                          capture_output=True, text=True)


def paquetes_fuente(ws: Path) -> list[str]:
    """Nombres de los paquetes que hay en src/Thirdparty (uno por línea)."""
    r = colcon(ws, "list", "--names-only", "--base-paths", str(ruta_thirdparty(ws)))
    return r.stdout.split()


def argumentos_test(base: str, paquetes: list[str], solo_headless: bool) -> list[str]:
    """Argumentos de ``colcon test``; sin GPU excluye TESTS_CON_RENDER con ``ctest -E``.

    ``--ctest-args`` se come todo lo que va detrás: tiene que ir al final.
    """
    args = ["test", "--base-paths", base, "--packages-select", *paquetes]
    if solo_headless:
        args += ["--ctest-args", "-E", "^(" + "|".join(TESTS_CON_RENDER) + ")$"]
    return args


def ejecutar_tests(ws: Path, paquetes: list[str]) -> int:
    """Lanza ``colcon test`` solo para ``paquetes``. Devuelve el código de salida."""
    solo_headless = os.environ.get("TUTORIAL_SOLO_HEADLESS") == "1"
    r = colcon(ws, *argumentos_test(str(ruta_thirdparty(ws)), paquetes, solo_headless))
    return r.returncode


def parsear_resumen(texto: str) -> dict[str, int]:
    """Extrae los números de una línea de ``colcon test-result``.

        "Summary: 120 tests, 0 errors, 1 failure, 3 skipped"
     → {"tests": 120, "errors": 0, "failures": 1, "skipped": 3}

    ``s?`` en la expresión regular admite singular y plural ("1 failure").
    Lanza ValueError si el texto no contiene una línea de resumen.
    """
    m = re.search(r"Summary: (\d+) tests?, (\d+) errors?, (\d+) failures?, (\d+) skipped",
                  texto)
    if not m:
        raise ValueError(f"No es una línea de resumen de colcon: {texto!r}")
    return dict(zip(("tests", "errors", "failures", "skipped"), map(int, m.groups())))


def ficheros_con_fallos(texto: str) -> list[str]:
    """Líneas de ``colcon test-result`` de ficheros con errores o fallos (sin el Summary).

    Ejemplo: ``build/p/test_results/p/test_x.gtest.xml: 5 tests, 1 error, 0 failures, …``
    """
    res = []
    for linea in texto.splitlines():
        m = re.search(r": \d+ tests?, (\d+) errors?, (\d+) failures?", linea)
        if m and not linea.startswith("Summary:") and (int(m.group(1)) or int(m.group(2))):
            res.append(linea.strip())
    return res


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Tests de mujoco_ros2_control desde fuente")
    parser.add_argument("--sin-ejecutar", action="store_true",
                        help="no lanzar colcon test; solo resumir resultados existentes")
    args = parser.parse_args(argv)
    ws = ruta_ws()

    paquetes = paquetes_fuente(ws)
    if not args.sin_ejecutar:
        ejecutar_tests(ws, paquetes)

    # Cada paquete guarda sus resultados en build/<paquete>/test_results.
    bases = [f"build/{p}" for p in paquetes if (ws / "build" / p).exists()]
    texto = "".join(colcon(ws, "test-result", "--test-result-base", b).stdout
                    for b in bases)
    totales = {"tests": 0, "errors": 0, "failures": 0, "skipped": 0}
    for linea in texto.splitlines():
        if linea.startswith("Summary:"):
            for clave, valor in parsear_resumen(linea).items():
                totales[clave] += valor

    n, f, e = totales["tests"], totales["failures"], totales["errors"]
    if n > 0 and f == 0 and e == 0:
        print(f"OK tests={n} fallos=0")
        return 0
    print(f"FALLO tests={n} fallos={f} errores={e}")
    con_fallos = ficheros_con_fallos(texto)
    for linea in con_fallos:
        print(f"  {linea}")
    # Detalle (mensaje de cada test fallido) de los paquetes afectados.
    for b in bases:
        if any(linea.startswith(f"{b}/") for linea in con_fallos):
            print(colcon(ws, "test-result", "--test-result-base", b, "--verbose").stdout)
    return 1


if __name__ == "__main__":
    sys.exit(main())
