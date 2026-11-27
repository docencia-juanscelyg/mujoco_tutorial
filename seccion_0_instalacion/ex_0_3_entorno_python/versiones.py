"""Lee las versiones congeladas del tutorial (``versions.yaml``).

``versions.yaml`` está en la raíz del repositorio y es la ÚNICA fuente de
números de versión: ningún script los escribe a mano.

Este ejemplo no usa ROS, así que no podemos preguntar al índice de paquetes
de ROS dónde está el fichero. Lo localizamos por su posición relativa:
    <raíz>/seccion_0_instalacion/ex_0_3_entorno_python/versiones.py
    parents[0] = ex_0_3_entorno_python, parents[1] = seccion_0..., parents[2] = <raíz>
"""
from pathlib import Path

import yaml

RAIZ_TUTORIAL = Path(__file__).resolve().parents[2]


def cargar(ruta: Path = RAIZ_TUTORIAL / "versions.yaml") -> dict:
    """Devuelve versions.yaml como diccionario."""
    with open(ruta, encoding="utf-8") as f:
        return yaml.safe_load(f)
