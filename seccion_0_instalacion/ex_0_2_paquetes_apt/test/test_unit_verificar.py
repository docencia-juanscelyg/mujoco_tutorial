"""Tests unitarios de ``evaluar()`` del verificador, con tiempos sintéticos."""
from ex_0_2_paquetes_apt.verificar_joint_states import evaluar

T50 = [i * 0.02 for i in range(101)]  # 2 s de marcas a 50 Hz


def test_sin_muestras():
    ok, linea = evaluar([], set())
    assert not ok and linea.startswith("FALLO")


def test_correcto():
    ok, linea = evaluar(T50, {"joint1", "joint2", "otra"})
    assert ok and linea.startswith("OK frecuencia=50.0"), linea


def test_frecuencia_baja():
    ok, linea = evaluar([i * 0.1 for i in range(20)], {"joint1", "joint2"})
    assert not ok and "10.0 Hz" in linea


def test_falta_articulacion():
    ok, linea = evaluar(T50, {"joint1"})
    assert not ok and "joint2" in linea
