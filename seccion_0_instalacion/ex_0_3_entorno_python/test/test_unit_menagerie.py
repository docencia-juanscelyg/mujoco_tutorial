"""Tests unitarios de ``abrir_menagerie.py`` (sin ventana ni descargas)."""
import mujoco

import abrir_menagerie
from versiones import cargar

# Modelo mínimo escrito en línea: un péndulo de una bola.
MODELO = """<mujoco><worldbody><body><joint type="hinge"/>
<geom type="sphere" size=".1" mass="1"/></body></worldbody></mujoco>"""


def test_se_ejecuta_en_un_venv():
    assert abrir_menagerie.en_venv(), (
        "Ejecuta los tests con el Python del venv: source ~/mujoco_tutorial/.venv/bin/activate")


def test_simular_headless_avanza_el_tiempo():
    m = mujoco.MjModel.from_xml_string(MODELO)
    assert abs(abrir_menagerie.simular_headless(m, 500) - 500 * m.opt.timestep) < 1e-9


def test_version_mujoco_python_congelada():
    assert mujoco.__version__ == cargar()["pip"]["mujoco"]
