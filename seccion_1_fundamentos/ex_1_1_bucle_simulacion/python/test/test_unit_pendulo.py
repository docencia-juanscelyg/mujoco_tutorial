"""Tests unitarios de pendulo.py: teoría, detección de cruces y medida del periodo."""
import math

import numpy as np
import pytest

import pendulo as p


@pytest.fixture(scope="module")
def modelo():
    return p.cargar_modelo()


def test_parametros_fisicos(modelo):
    inercia, masa, distancia, gravedad = p.parametros_fisicos(modelo)
    # I = m·L² + (2/5)·m·r² con m = 1 kg, L = 1 m, r = 0.05 m
    assert inercia == pytest.approx(1.0 + 0.4 * 0.05 ** 2, rel=1e-9)
    assert (masa, distancia, gravedad) == pytest.approx((1.0, 1.0, 9.81))


def test_integral_eliptica():
    assert p.integral_eliptica_k(0.0) == pytest.approx(math.pi / 2)
    assert p.integral_eliptica_k(math.sin(math.radians(45))) == pytest.approx(1.854075, rel=1e-6)


def test_cruces_ascendentes_interpola():
    t = np.linspace(0, 2, 2001)
    cruces = p.cruces_ascendentes(t, np.sin(2 * np.pi * (t - 0.1)))
    assert cruces == pytest.approx([0.1, 1.1], abs=1e-6)


@pytest.mark.parametrize("grados", [5, 30, 90, 150])
def test_periodo_medido_igual_a_teoria_exacta(modelo, grados):
    theta0 = math.radians(grados)
    medido = p.periodo_medido(*p.simular(modelo, theta0, 10.0))
    exacto = p.periodo_exacto(modelo, theta0)
    assert abs(medido - exacto) / exacto < 1e-6


def test_aproximacion_angulo_pequeno_falla_a_gran_amplitud(modelo):
    t0 = p.periodo_angulos_pequenos(modelo)
    medido = p.periodo_medido(*p.simular(modelo, math.radians(90), 10.0))
    assert medido / t0 > 1.15          # a 90° el periodo es un 18 % mayor
