"""Tests del perfil de mandos (sin ROS)."""
import pytest

from ex_5_2_moveit_servo.perfil import PERFIL, Fase, duracion_total, fase_en, velocidad_media


def test_fases_en_orden_y_fin():
    assert duracion_total() == pytest.approx(sum(f.duracion for f in PERFIL))
    assert fase_en(0.0)[1] is PERFIL[0]
    assert fase_en(PERFIL[0].duracion + 0.01)[0] == 1
    assert fase_en(duracion_total() + 0.01) is None


def test_bajar_pide_mas_de_lo_que_cabe():
    """La fase de bajada pide más recorrido que la altura del TCP sobre la mesa (0.28 m)."""
    bajar = next(f for f in PERFIL if f.velocidad[2] < 0)
    assert -bajar.velocidad[2] * bajar.duracion > 0.28 + 0.1


def test_lateral_vuelve_al_centro():
    dy = sum(f.velocidad[1] * f.duracion for f in PERFIL)
    assert dy == pytest.approx(0.0, abs=1e-12)


def test_velocidad_media():
    muestras = [(t * 0.1, (0.06 * t * 0.1, -0.02 * t * 0.1, 1.0)) for t in range(11)]
    vx, vy, vz = velocidad_media(muestras)
    assert (vx, vy, vz) == pytest.approx((0.06, -0.02, 0.0))


def test_perfil_propio():
    perfil = (Fase("a", 1.0, (1, 0, 0)), Fase("b", 2.0, (0, 1, 0)))
    assert fase_en(2.5, perfil)[1].nombre == "b"
    assert duracion_total(perfil) == 3.0
