#!/usr/bin/env python3
"""Ejecuta los tests de todos los ejemplos Python sin ROS (formato A) en un entorno limpio.

Formato A = carpeta con ``pytest.ini`` y ``COLCON_IGNORE``. Cada una se prueba con
``python -m pytest -q`` en un entorno mínimo (como ``env -i``): ``HOME``, un ``PATH``
con el venv delante y las variables de pantalla y EGL. Sin nada de ROS, así que
demuestra que esos ejemplos no dependen de ROS.

    source ~/mujoco_tutorial/.venv/bin/activate
    python tools/tests_sin_ros.py                  # todas las carpetas
    TUTORIAL_SOLO_HEADLESS=1 python tools/tests_sin_ros.py    # como en el CI

Código de salida: 0 si todas pasan.
"""
import os
import subprocess
import sys
from pathlib import Path

RAIZ = Path(__file__).resolve().parents[1]
# Variables que sí se heredan: pantalla, EGL/Mesa y la opción de omitir los tests de render.
HEREDADAS = ("HOME", "DISPLAY", "WAYLAND_DISPLAY", "XDG_RUNTIME_DIR", "XAUTHORITY",
             "MUJOCO_GL", "TUTORIAL_SOLO_HEADLESS", "__EGL_VENDOR_LIBRARY_FILENAMES",
             "LIBGL_ALWAYS_SOFTWARE", "GALLIUM_DRIVER")


def carpetas_formato_a() -> list[Path]:
    """Carpetas de ejemplo con pytest.ini y COLCON_IGNORE, en orden."""
    return sorted(p.parent for p in RAIZ.glob("seccion_*/**/pytest.ini")
                  if (p.parent / "COLCON_IGNORE").exists() and ".pytest_cache" not in p.parts)


def entorno_limpio() -> dict[str, str]:
    """HOME, PATH con el bin del Python actual (el venv) y las variables de HEREDADAS."""
    env = {k: os.environ[k] for k in HEREDADAS if k in os.environ}
    env["PATH"] = f"{Path(sys.executable).parent}:/usr/bin:/bin"
    return env


def main() -> int:
    if sys.prefix == sys.base_prefix:
        print("Activa antes el venv del tutorial (source <ws>/.venv/bin/activate)")
        return 2
    fallos = []
    for carpeta in carpetas_formato_a():
        nombre = carpeta.relative_to(RAIZ)
        print(f"::group::{nombre}" if os.environ.get("GITHUB_ACTIONS") else f"== {nombre}",
              flush=True)
        r = subprocess.run([sys.executable, "-m", "pytest", "-q"], cwd=carpeta,
                           env=entorno_limpio())
        if os.environ.get("GITHUB_ACTIONS"):
            print("::endgroup::", flush=True)
        if r.returncode != 0:
            fallos.append(str(nombre))
    print(f"\n{len(carpetas_formato_a())} carpetas, {len(fallos)} con fallos"
          + (f": {', '.join(fallos)}" if fallos else ""))
    return 1 if fallos else 0


if __name__ == "__main__":
    sys.exit(main())
