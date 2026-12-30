#!/usr/bin/env python3
"""Construye la página web del tutorial con Material for MkDocs.

    python3 tools/construir_web.py            # build/web (es lo que publica el workflow)
    python3 tools/construir_web.py --servir   # http://127.0.0.1:8000/mujoco_tutorial/

Crea un venv propio en ``build/venv_web`` con las versiones de ``versions.yaml``
(sección ``web``). La construcción es estricta: falla si hay un enlace roto o si un
fichero de código no se incrusta. Necesita python3-venv, python3-yaml y git.
"""
import argparse
import os
import subprocess
import sys
import venv
from pathlib import Path

import yaml

RAIZ = Path(__file__).resolve().parents[1]
VENV = RAIZ / "build" / "venv_web"


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--servir", action="store_true",
                        help="servidor local con recarga automática")
    args = parser.parse_args(argv)

    versiones = yaml.safe_load((RAIZ / "versions.yaml").read_text(encoding="utf-8"))["web"]
    paquetes = [f"{nombre}=={version}" for nombre, version in versiones.items()]
    python = VENV / "bin" / "python"
    if not python.exists():
        venv.create(VENV, with_pip=True)
    # -I (modo aislado): el PYTHONPATH de ROS no se mezcla con este venv.
    subprocess.run([python, "-I", "-m", "pip", "install", "-q", "--disable-pip-version-check",
                    *paquetes], check=True)
    orden = ["serve"] if args.servir else ["build", "--strict", "--clean"]
    return subprocess.run([python, "-I", "-m", "mkdocs", *orden, "-f",
                           RAIZ / "web" / "mkdocs.yml"],
                          # Aviso sobre MkDocs 2: aquí la versión está fijada.
                          env={**os.environ, "NO_MKDOCS_2_WARNING": "1"}).returncode


if __name__ == "__main__":
    sys.exit(main())
