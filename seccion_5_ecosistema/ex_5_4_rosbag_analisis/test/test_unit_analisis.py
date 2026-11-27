"""Tests de las funciones de análisis con señales sintéticas de solución conocida."""
import math

import numpy as np
import pytest

from ex_5_4_rosbag_analisis import analisis as an

DT = 0.01
T = np.arange(0.0, 12.0, DT)


def senal(t):
    return np.array([an.excitacion(x)[0] for x in t])


def test_excitacion_continua_en_el_chirp():
    """El barrido empieza en sin(0): sin salto en t = 4 s salvo el escalón previsto."""
    assert an.excitacion(4.0)[0] == pytest.approx(0.0, abs=1e-12)
    assert an.excitacion(1.0) == (-0.5, 0.6)
    assert an.excitacion(3.0) == (0.3, -0.4)


@pytest.mark.parametrize("retardo", [0.0, 0.03, 0.07])
def test_retardo_detectado(retardo):
    """Señal retrasada y con ruido: el retardo se recupera con error ≤ 1 muestra."""
    rng = np.random.default_rng(1)
    a = senal(T)
    b = senal(T - retardo) + rng.normal(0, 0.002, T.shape)
    assert an.retardo(a, b, DT, 0.2) == pytest.approx(retardo, abs=DT + 1e-9)


def test_desplazar_compensa_y_rmse():
    # Señal suave: con escalones, T − 0.05 cae a un lado u otro del salto por redondeo.
    a = np.sin(2 * math.pi * 0.5 * T)
    b = np.sin(2 * math.pi * 0.5 * (T - 0.05))
    assert an.rmse(a, b) > 0.02
    assert an.rmse(a[:-10], an.desplazar(b, 0.05, DT)[:-10]) < 1e-9
    assert an.rmse(a, a) == 0.0


def test_ruido_estimado():
    """σ estimada en un tramo suave con ruido 0.002: ±15 %."""
    rng = np.random.default_rng(2)
    t = np.arange(0, 2, DT)
    x = 0.1 * np.sin(2 * math.pi * 0.2 * t) + rng.normal(0, 0.002, t.shape)
    assert an.ruido(x) == pytest.approx(0.002, rel=0.15)


def test_remuestrear():
    t = np.array([0.0, 1.0, 2.0])
    x = np.array([0.0, 10.0, 0.0])
    assert an.remuestrear(t, x, np.array([0.5, 1.5])) == pytest.approx([5.0, 5.0])
