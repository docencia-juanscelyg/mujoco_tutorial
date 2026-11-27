"""Tests del mundo editable (sin ROS)."""
import os

import numpy as np
import pytest

from ex_3_4_servicios_sim.mundo import RADIO, Mundo

MODELO = os.path.join(os.path.dirname(__file__), "..", "models", "arena.xml")


def test_anadir_conserva_el_estado_existente():
    w = Mundo(MODELO)
    w.anadir_esfera()
    for _ in range(250):                      # 0.5 s: la primera esfera cae
        w.paso()
    antes = w.posiciones()["objeto_0"].copy()
    t = w.d.time
    w.anadir_esfera()
    assert w.d.time == pytest.approx(t)       # el tiempo no se reinicia
    assert w.posiciones()["objeto_0"] == pytest.approx(antes)
    assert w.posiciones()["objeto_1"][2] == pytest.approx(0.5)


def test_las_esferas_caen_hasta_el_suelo():
    w = Mundo(MODELO)
    w.anadir_esfera()
    for _ in range(1000):
        w.paso()
    assert w.posiciones()["objeto_0"][2] == pytest.approx(RADIO, abs=2e-3)


def test_pausa_congela_el_tiempo():
    w = Mundo(MODELO)
    w.paso()
    w.pausado = True
    t = w.d.time
    assert not w.paso() and w.d.time == t


def test_reiniciar_quita_objetos_y_vuelve_a_cero():
    w = Mundo(MODELO)
    w.anadir_esfera()
    for _ in range(100):
        w.paso()
    nbody = w.m.nbody
    w.reiniciar()
    assert w.d.time == 0.0 and w.objetos == [] and w.m.nbody == nbody - 1
