"""Tests de integración: ejecuta los scripts como lo haría el usuario."""
import re
import subprocess
import sys
from pathlib import Path

CARPETA = Path(__file__).resolve().parents[1]


def _ejecutar(script, *args):
    return subprocess.run([sys.executable, str(CARPETA / script), *args],
                          capture_output=True, text=True, timeout=120)


def test_pendulo_imprime_tabla():
    r = _ejecutar("pendulo.py", "--theta0", "10", "120", "--duracion", "10")
    assert r.returncode == 0, r.stderr
    filas = re.findall(r"^\s*(\d+\.\d)\s+([\d.]+)\s+([\d.]+)\s+([\d.e+-]+)", r.stdout, re.M)
    assert [f[0] for f in filas] == ["10.0", "120.0"]
    for _, medido, exacto, error in filas:
        assert float(error) < 1e-6


def test_bucle_tiempo_real_sin_visor():
    r = _ejecutar("visor_pendulo.py", "--sin-visor", "--segundos", "1")
    assert r.returncode == 0, r.stderr
    factor = float(re.search(r"factor=([\d.]+)", r.stdout).group(1))
    assert 0.9 < factor < 1.05, f"el bucle no va a tiempo real: factor {factor}"
