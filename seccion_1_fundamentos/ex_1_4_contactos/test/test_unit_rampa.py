"""Tests de caja_rampa.py: Coulomb (quieta / desliza) y efecto del modelo de contacto."""
import math

import numpy as np
import pytest

import caja_rampa as c

MU = 0.5
LIMITE = math.atan(MU)


def test_rotacion_y_ortonormal():
    _, rot = c.rotacion_y(0.3)
    assert rot @ rot.T == pytest.approx(np.eye(3))
    assert rot @ [1, 0, 0] == pytest.approx([math.cos(0.3), 0, math.sin(0.3)])


def test_aceleracion_teorica():
    assert c.aceleracion_teorica(math.radians(10), MU) == 0.0
    assert c.aceleracion_teorica(math.radians(30), MU) == pytest.approx(
        9.81 * (0.5 - MU * math.sqrt(3) / 2))


@pytest.mark.parametrize("grados", [10, 20, math.degrees(LIMITE) - 1])
def test_por_debajo_del_limite_no_desliza(grados):
    s, _ = c.soltar_caja(math.radians(grados), MU)
    assert s < 1e-3, f"la caja se ha movido {s * 1000:.2f} mm"


@pytest.mark.parametrize("grados", [30, 40])
def test_por_encima_del_limite_desliza_con_la_aceleracion_teorica(grados):
    _, a = c.soltar_caja(math.radians(grados), MU)
    a_teo = c.aceleracion_teorica(math.radians(grados), MU)
    assert abs(a - a_teo) / a_teo < 0.05


def test_contacto_blando_repta():
    # Justo bajo el límite: con cono piramidal e impratio 1 la caja avanza
    # milímetros; con cono elíptico e impratio 10, menos de 1 mm.
    angulo = LIMITE - math.radians(1)
    blando, _ = c.soltar_caja(angulo, MU, cono="pyramidal", impratio=1)
    duro, _ = c.soltar_caja(angulo, MU, cono="elliptic", impratio=10)
    assert blando > 3e-3 and duro < 1e-3 and blando > 10 * duro
