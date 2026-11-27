"""Tests de integración: ejecuta ``comparar_versiones.py`` como proceso.

1. Contra el mujoco.h real de mujoco_vendor → código 0 y línea "OK".
2. Contra una cabecera falsa con versión 3.0.0 → código 1 y "ERROR: ...3.0.0".
"""
import subprocess
import sys
from pathlib import Path

SCRIPT = Path(__file__).resolve().parents[1] / "comparar_versiones.py"


def _ejecutar(*args):
    return subprocess.run([sys.executable, str(SCRIPT), *args],
                          capture_output=True, text=True, timeout=60)


def test_versiones_coinciden_en_esta_maquina():
    r = _ejecutar()
    assert r.returncode == 0, f"Salida:\n{r.stdout}{r.stderr}"
    assert any(linea.startswith("OK") for linea in r.stdout.splitlines())


def test_detecta_discrepancia(tmp_path):
    falsa = tmp_path / "mujoco.h"
    falsa.write_text("#define mjVERSION_HEADER 3000000\n")
    r = _ejecutar("--cabecera", str(falsa))
    assert r.returncode == 1
    assert any(linea.startswith("ERROR: ") and "3.0.0" in linea
               for linea in r.stdout.splitlines())
