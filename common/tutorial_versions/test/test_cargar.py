"""Comprueba que versions.yaml tiene las claves que usan el resto de paquetes."""
from pathlib import Path

from tutorial_versions import cargar

YAML_FUENTE = Path(__file__).resolve().parents[3] / "versions.yaml"


def test_claves_minimas():
    v = cargar(YAML_FUENTE)
    assert v["plataforma"]["ros_distro"]
    assert v["plataforma"]["ubuntu"]
    assert v["mujoco"]["c"]


def test_pip_mujoco_igual_a_c():
    v = cargar(YAML_FUENTE)
    assert v["pip"]["mujoco"] == v["mujoco"]["c"], (
        "versions.yaml incoherente: pip.mujoco debe ser idéntico a mujoco.c")
