"""Acceso a las versiones congeladas del tutorial (versions.yaml) desde ROS.

Para paquetes colcon con ROS. Los ejemplos Python sin ROS usan su propio
``versiones.py``, que localiza el YAML por ruta relativa.

Uso:
    from tutorial_versions import cargar
    v = cargar()
    v["pip"]["mujoco"]   # -> "3.12.0"
"""
from pathlib import Path

import yaml

__all__ = ["cargar", "ruta_versions_yaml"]


def ruta_versions_yaml() -> Path:
    """Ruta al versions.yaml instalado en ``share/tutorial_versions``.

    ``get_package_share_directory`` consulta el índice de ament, así que
    funciona igual si el paquete está en /opt/ros o en el workspace.
    """
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory("tutorial_versions")) / "versions.yaml"


def cargar(ruta: Path | None = None) -> dict:
    """Devuelve versions.yaml como diccionario (por defecto, la copia instalada)."""
    with open(ruta or ruta_versions_yaml(), encoding="utf-8") as f:
        return yaml.safe_load(f)
