"""Tests unitarios de las funciones puras de ``utilidades.py``."""
import pytest

from ex_0_2_paquetes_apt.utilidades import error_maximo, frecuencia_media


def test_frecuencia_media():
    assert frecuencia_media([0.0, 0.02, 0.04, 0.06]) == pytest.approx(50.0)
    assert frecuencia_media([1.0]) == 0.0
    assert frecuencia_media([]) == 0.0


def test_error_maximo():
    assert error_maximo(["a", "b"], [0.1, -0.2], {"a": 0.0, "b": 0.0}) == pytest.approx(0.2)
    with pytest.raises(KeyError):
        error_maximo(["a"], [0.0], {"b": 0.0})
