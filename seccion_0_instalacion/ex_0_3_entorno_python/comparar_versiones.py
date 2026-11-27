"""Ejemplo 0.3 — ¿Coinciden MuJoCo de Python y MuJoCo de C?

En el tutorial conviven DOS copias de la librería de MuJoCo:
  - la que trae el paquete pip ``mujoco`` (la usan los scripts Python);
  - la de ``mujoco_vendor`` (apt), que enlazan los paquetes C++ y
    ``mujoco_ros2_control``.
Si sus versiones difieren, un mismo modelo puede comportarse distinto en
Python y en C++, o directamente no cargar. Este script compara tres números:

    pip mujoco      → mujoco.__version__
    mujoco_vendor   → #define mjVERSION_HEADER en su mujoco.h
    versions.yaml   → clave mujoco.c (la versión congelada del tutorial)

Ejemplo **sin ROS**: la cabecera de mujoco_vendor se lee como un fichero de
/opt/ros/<distro>/..., sin hacer ``source``.

Uso (con el venv activado):
    python comparar_versiones.py
    python comparar_versiones.py --cabecera /ruta/a/otro/mujoco.h

Salida: ``OK: ...`` y código 0, o una línea ``ERROR: ...`` por discrepancia
y código 1.
"""
import argparse
import re
import sys
from pathlib import Path

from versiones import cargar


def ruta_cabecera_vendor(ros_distro: str) -> Path:
    """Ruta de ``mujoco.h`` que instala el paquete apt de mujoco_vendor."""
    return (Path("/opt/ros") / ros_distro / "opt" / "mujoco_vendor" /
            "include" / "mujoco" / "mujoco.h")


def formatear_version(entera: int) -> str:
    """Convierte la versión entera de MuJoCo en texto: 3012000 → "3.12.0".

    MuJoCo codifica la versión como MAYOR·1 000 000 + MENOR·1 000 + PARCHE.
    """
    return f"{entera // 1_000_000}.{(entera // 1_000) % 1_000}.{entera % 1_000}"


def version_c_desde_cabecera(texto: str) -> str:
    """Extrae la versión de la línea ``#define mjVERSION_HEADER 3012000``.

    La expresión regular busca, al principio de una línea (``re.MULTILINE``),
    ``#define``, el nombre de la macro y un número (grupo 1).
    Lanza ``ValueError`` si el texto no contiene esa definición.
    """
    m = re.search(r"^\s*#define\s+mjVERSION_HEADER\s+(\d+)", texto, re.MULTILINE)
    if not m:
        raise ValueError("No se encuentra '#define mjVERSION_HEADER' en la cabecera")
    return formatear_version(int(m.group(1)))


def version_python() -> str:
    """Versión del paquete pip ``mujoco`` que importa ESTE intérprete."""
    import mujoco
    return mujoco.__version__


def comparar(v_python: str, v_c: str, v_congelada: str) -> list[str]:
    """Compara las tres versiones dos a dos y devuelve los errores (o ``[]``).

    Cada error nombra las dos versiones que difieren, para que el mensaje
    diga exactamente qué hay que reinstalar.
    """
    errores = []
    if v_python != v_c:
        errores.append(f"pip mujoco {v_python} != mujoco_vendor {v_c}")
    if v_c != v_congelada:
        errores.append(f"mujoco_vendor {v_c} != versions.yaml {v_congelada}")
    if v_python != v_congelada:
        errores.append(f"pip mujoco {v_python} != versions.yaml {v_congelada}")
    return errores


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Compara MuJoCo Python vs C")
    parser.add_argument("--cabecera", type=Path, default=None,
                        help="mujoco.h a usar (por defecto, el de mujoco_vendor)")
    args = parser.parse_args(argv)

    v = cargar()
    congelada = v["mujoco"]["c"]
    cabecera = args.cabecera or ruta_cabecera_vendor(v["plataforma"]["ros_distro"])

    v_c = version_c_desde_cabecera(cabecera.read_text(encoding="utf-8"))
    v_py = version_python()
    errores = comparar(v_py, v_c, congelada)

    for err in errores:
        print(f"ERROR: {err}")
    if errores:
        print("Solución: pip install mujoco==<versión de mujoco_vendor> dentro del venv "
              "(ver docs/instalacion.md).")
        return 1
    print(f"OK: MuJoCo {v_py} en Python, C (mujoco_vendor) y versions.yaml")
    return 0


if __name__ == "__main__":
    sys.exit(main())
