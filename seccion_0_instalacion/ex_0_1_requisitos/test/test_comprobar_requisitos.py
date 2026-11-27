"""Test de integración: ejecuta el script como lo haría el usuario.

Comprueba la máquina REAL: si falla, el mensaje dice qué comprobación está en
rojo. Es la prueba de que el equipo está listo para el tutorial.
"""
import subprocess
import sys
from pathlib import Path

SCRIPT = Path(__file__).resolve().parents[1] / "comprobar_requisitos.py"


def test_sistema_en_verde():
    r = subprocess.run([sys.executable, str(SCRIPT), "--sin-color"],
                       capture_output=True, text=True, timeout=60)
    for nombre in ("ubuntu", "ros", "opengl", "gpu", "egl"):
        assert f"] {nombre}" in r.stdout, f"falta la comprobación '{nombre}'"
    rojas = [linea for linea in r.stdout.splitlines() if "[FALLO" in linea]
    assert not rojas, "Comprobaciones en rojo:\n" + "\n".join(rojas)
    assert "RESULTADO: VERDE" in r.stdout
    assert r.returncode == 0
