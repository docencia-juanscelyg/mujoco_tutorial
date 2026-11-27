"""Dónde está el workspace y dónde van las fuentes de terceros.

Funciones sin efectos secundarios: solo calculan rutas. Las usan los dos
ejecutables del ejemplo y los tests.
"""
import os
from pathlib import Path

# Las fuentes de terceros van FUERA del repositorio del tutorial, pero dentro
# de src/ para que colcon las encuentre: <ws>/src/Thirdparty/<repo>.
SUBDIR_THIRDPARTY = Path("src") / "Thirdparty"


def ruta_ws() -> Path:
    """Raíz del workspace colcon.

    1. Si existe la variable de entorno TUTORIAL_WS, se usa (útil en tests).
    2. Si no, se deduce de dónde está instalado este paquete:
       get_package_prefix → <ws>/install/ex_0_5_ros2_control_fuente,
       y dos niveles por encima está <ws>.
    """
    if os.environ.get("TUTORIAL_WS"):
        return Path(os.environ["TUTORIAL_WS"]).resolve()
    from ament_index_python.packages import get_package_prefix

    return Path(get_package_prefix("ex_0_5_ros2_control_fuente")).resolve().parents[1]


def ruta_thirdparty(ws: Path) -> Path:
    """<ws>/src/Thirdparty."""
    return ws / SUBDIR_THIRDPARTY


def nombre_repo(url: str) -> str:
    """Nombre de la carpeta que crearía ``git clone``.

    https://github.com/x/mujoco_ros2_control.git → mujoco_ros2_control
    """
    return url.rstrip("/").rsplit("/", 1)[-1].removesuffix(".git")
