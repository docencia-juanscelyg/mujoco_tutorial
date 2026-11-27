"""Tests de rendimiento.py. Los que miden de verdad son "solo local" (necesitan EGL)."""
import math

import pytest

from tutorial_diag import rendimiento as r


def test_factor_tiempo_real():
    assert r.factor_tiempo_real(5.0, 0.5) == pytest.approx(10.0)
    assert math.isinf(r.factor_tiempo_real(1.0, 0.0))


@pytest.mark.solo_local
def test_comprobar_rendimiento_devuelve_dos_filas():
    res = r.comprobar_rendimiento()
    assert [x.nombre for x in res] == ["tiempo real", "render EGL"]
    assert res[0].detalle.startswith("RTF=") and res[1].detalle.startswith("FPS=")
