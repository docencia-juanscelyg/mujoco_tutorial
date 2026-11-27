"""Tests unitarios de las funciones de ``comparar_versiones.py``."""
import pytest

import comparar_versiones as c

CABECERA = "/* ... */\n#define mjVERSION_HEADER 3012000\n#define otra 1\n"


def test_formatear_version():
    assert c.formatear_version(3012000) == "3.12.0"
    assert c.formatear_version(3002007) == "3.2.7"


def test_version_c_desde_cabecera():
    assert c.version_c_desde_cabecera(CABECERA) == "3.12.0"
    with pytest.raises(ValueError):
        c.version_c_desde_cabecera("sin definicion")


def test_version_python():
    import mujoco
    assert c.version_python() == mujoco.__version__


def test_comparar():
    assert c.comparar("3.12.0", "3.12.0", "3.12.0") == []
    errores = c.comparar("3.11.0", "3.12.0", "3.12.0")
    assert any("3.11.0" in e and "3.12.0" in e for e in errores)
