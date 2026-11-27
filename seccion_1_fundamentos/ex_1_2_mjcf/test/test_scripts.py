"""Tests de integración: ejecuta los scripts como lo haría el usuario."""
import re
import subprocess
import sys
from pathlib import Path

CARPETA = Path(__file__).resolve().parents[1]


def _ejecutar(script, *args):
    return subprocess.run([sys.executable, str(CARPETA / script), *args],
                          capture_output=True, text=True, timeout=60)


def test_inspeccionar_modelo():
    r = _ejecutar("inspeccionar_modelo.py")
    assert r.returncode == 0, r.stderr
    assert "joint 'codo' hinge" in r.stdout
    errores = [float(e) for e in re.findall(r"error(?: máx)?=([\d.e+-]+)", r.stdout)]
    assert len(errores) == 2 and max(errores) < 1e-9


def test_cinematica_directa():
    r = _ejecutar("cinematica_directa.py")
    assert r.returncode == 0, r.stderr
    error = float(re.search(r"rango: ([\d.e+-]+) m", r.stdout).group(1))
    assert error < 1e-12
