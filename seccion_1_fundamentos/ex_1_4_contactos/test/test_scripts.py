"""Tests de integración: ejecuta los scripts como lo haría el usuario."""
import re
import subprocess
import sys
from pathlib import Path

CARPETA = Path(__file__).resolve().parents[1]


def _ejecutar(script, *args):
    return subprocess.run([sys.executable, str(CARPETA / script), *args],
                          capture_output=True, text=True, timeout=120)


def test_caja_rampa():
    r = _ejecutar("caja_rampa.py", "--angulos", "20", "35")
    assert r.returncode == 0, r.stderr
    filas = re.findall(r"^\s*([\d.]+)\s+([\d.]+)\s+([\d.]+)\s+([\d.]+)\s+(sí|no)", r.stdout, re.M)
    assert [(f[0], f[4]) for f in filas] == [("20.0", "no"), ("35.0", "sí")]
    assert float(filas[0][1]) < 1.0                      # < 1 mm
    assert abs(float(filas[1][2]) / float(filas[1][3]) - 1) < 0.05


def test_comparar_integradores():
    r = _ejecutar("comparar_integradores.py")
    assert r.returncode == 0, r.stderr
    inestables = re.findall(r"^\s*(.+?)\s+(\w+)\s+NO\s", r.stdout, re.M)
    assert sorted(inestables) == sorted([("amortiguado", "RK4"), ("servo rígido", "Euler"),
                                         ("servo rígido", "RK4")])
