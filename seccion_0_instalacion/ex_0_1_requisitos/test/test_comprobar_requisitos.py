"""Tests de integración: ejecutan el script como lo haría el usuario.

``test_sistema_en_verde`` comprueba la máquina REAL: si falla, el mensaje dice
qué comprobación está en rojo. Es la prueba de que el equipo está listo para el
tutorial. Exige GPU, así que es *solo local*.

``test_sistema_sin_gpu`` es la versión para el CI (runners sin GPU): todo en
verde salvo, como mucho, la comprobación ``gpu``.
"""
import subprocess
import sys
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parents[1] / "comprobar_requisitos.py"
COMPROBACIONES = ("ubuntu", "ros", "opengl", "gpu", "egl")


def ejecutar_script() -> subprocess.CompletedProcess:
    """Ejecuta comprobar_requisitos.py sin colores y comprueba que salen las 5 filas."""
    r = subprocess.run([sys.executable, str(SCRIPT), "--sin-color"],
                       capture_output=True, text=True, timeout=60)
    for nombre in COMPROBACIONES:
        assert f"] {nombre}" in r.stdout, f"falta la comprobación '{nombre}'"
    return r


def en_rojo(salida: str) -> list[str]:
    return [linea for linea in salida.splitlines() if "[FALLO" in linea]


@pytest.mark.solo_local
def test_sistema_en_verde():
    r = ejecutar_script()
    rojas = en_rojo(r.stdout)
    assert not rojas, "Comprobaciones en rojo:\n" + "\n".join(rojas)
    assert "RESULTADO: VERDE" in r.stdout
    assert r.returncode == 0


def test_sistema_sin_gpu():
    r = ejecutar_script()
    rojas = [linea for linea in en_rojo(r.stdout) if "] gpu" not in linea]
    assert not rojas, "Comprobaciones en rojo (sin contar la GPU):\n" + "\n".join(rojas)
    # El código de salida es coherente con el resultado impreso.
    assert r.returncode == (0 if "RESULTADO: VERDE" in r.stdout else 1)
