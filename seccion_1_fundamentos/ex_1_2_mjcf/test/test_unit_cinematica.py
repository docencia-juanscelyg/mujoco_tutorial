"""Tests de cinemática directa: MuJoCo frente a la fórmula analítica."""
import mujoco
import numpy as np
import pytest

from cinematica_directa import error_maximo_rejilla, posicion_efector
from modelo import cargar_modelo, cinematica_analitica, longitudes


@pytest.fixture(scope="module")
def modelo():
    return cargar_modelo()


def test_longitudes_leidas_del_modelo(modelo):
    assert longitudes(modelo) == pytest.approx((0.5, 0.4))


def test_brazo_estirado(modelo):
    xyz = posicion_efector(modelo, mujoco.MjData(modelo), 0.0, 0.0)
    assert xyz == pytest.approx([0.9, 0.0, 0.14])


def test_cinematica_analitica_casos_conocidos():
    assert cinematica_analitica(np.pi / 2, 0, 0.5, 0.4) == pytest.approx([0, 0.9], abs=1e-12)
    assert cinematica_analitica(0, np.pi / 2, 0.5, 0.4) == pytest.approx([0.5, 0.4], abs=1e-12)


def test_rejilla_completa_coincide(modelo):
    assert error_maximo_rejilla(modelo, n=15) < 1e-12
