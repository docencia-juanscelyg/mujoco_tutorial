"""Tests de la cinemática diferencial y de la odometría (sin ROS ni MuJoCo)."""
import math

import pytest

from ex_5_3_turtlebot_easynav.cinematica import (
    OdometriaRuedas, quat_yaw, ruedas_desde_twist, yaw_de_quat)

R, L = 0.033, 0.16


@pytest.mark.parametrize("v,w", [(0.2, 0.0), (0.0, 1.0), (0.1, -0.5), (-0.05, 0.3)])
def test_twist_ida_y_vuelta(v, w):
    """(v, ω) → ruedas → (v, ω) recupera los valores (error < 1e-12)."""
    wi, wd = ruedas_desde_twist(v, w, R, L)
    assert R * (wd + wi) / 2 == pytest.approx(v, abs=1e-12)
    assert R * (wd - wi) / L == pytest.approx(w, abs=1e-12)


def test_saturacion_conserva_curvatura():
    """Si una rueda supera w_max se escalan las dos: la curvatura v/ω no cambia."""
    wi, wd = ruedas_desde_twist(0.5, 2.0, R, L, w_max=6.67)
    assert max(abs(wi), abs(wd)) == pytest.approx(6.67)
    v, w = R * (wd + wi) / 2, R * (wd - wi) / L
    assert v / w == pytest.approx(0.5 / 2.0, rel=1e-12)


def _simular(odo, wi, wd, t, dt=0.001):
    phi_i = phi_d = 0.0
    odo.actualizar(phi_i, phi_d, dt)
    for _ in range(int(round(t / dt))):
        phi_i += wi * dt
        phi_d += wd * dt
        odo.actualizar(phi_i, phi_d, dt)


def test_odometria_recta():
    odo = OdometriaRuedas(R, L)
    _simular(odo, 5.0, 5.0, 2.0)
    assert odo.x == pytest.approx(5.0 * R * 2.0, abs=1e-9)
    assert abs(odo.y) < 1e-12 and abs(odo.theta) < 1e-12


def test_odometria_arco_frente_a_la_exacta():
    """Arco de circunferencia: la pose integrada coincide con la exacta (< 1e-6 m)."""
    wi, wd = ruedas_desde_twist(0.1, 0.5, R, L)
    odo = OdometriaRuedas(R, L)
    _simular(odo, wi, wd, 4.0)
    radio, theta = 0.1 / 0.5, 0.5 * 4.0
    assert odo.x == pytest.approx(radio * math.sin(theta), abs=1e-6)
    assert odo.y == pytest.approx(radio * (1 - math.cos(theta)), abs=1e-6)
    assert odo.theta == pytest.approx(theta, abs=1e-9)
    assert odo.v == pytest.approx(0.1, abs=1e-9) and odo.w == pytest.approx(0.5, abs=1e-9)


@pytest.mark.parametrize("theta", [0.0, 0.7, -2.5, math.pi - 1e-3])
def test_cuaternion_yaw(theta):
    assert yaw_de_quat(*quat_yaw(theta)) == pytest.approx(theta, abs=1e-12)
