"""Tests de comparar_integradores.py: precisión y estabilidad de cada integrador."""
import pytest

import comparar_integradores as ci


def test_rk4_conserva_la_energia_mucho_mejor():
    rk4 = ci.ejecutar("conservativo", "RK4")["deriva_energia"]
    euler = ci.ejecutar("conservativo", "Euler")["deriva_energia"]
    assert rk4 < 1e-5 and euler > 1e-3


@pytest.mark.parametrize("integrador,estable", [
    ("Euler", True), ("implicit", True), ("implicitfast", True), ("RK4", False)])
def test_amortiguamiento_rigido(integrador, estable):
    # MuJoCo integra el damping de las joints de forma implícita en Euler y en los
    # implícitos; RK4 es explícito y diverge con dt = 10 ms.
    assert ci.ejecutar("amortiguado", integrador, segundos=5)["estable"] is estable


@pytest.mark.parametrize("integrador,estable", [
    ("Euler", False), ("implicit", True), ("implicitfast", True), ("RK4", False)])
def test_servo_rigido(integrador, estable):
    # El kv de un actuador solo se integra implícitamente con implicit/implicitfast.
    assert ci.ejecutar("servo rígido", integrador, segundos=5)["estable"] is estable
