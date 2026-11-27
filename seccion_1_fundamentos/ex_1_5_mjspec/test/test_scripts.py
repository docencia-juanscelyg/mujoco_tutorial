"""Test de integración: ejecuta el generador como lo haría el usuario."""
import re
import subprocess
import sys
from pathlib import Path

import mujoco

SCRIPT = Path(__file__).resolve().parents[1] / "generador_escenas.py"


def test_generador_guarda_mjcf(tmp_path):
    salida = tmp_path / "escena.xml"
    r = subprocess.run([sys.executable, str(SCRIPT), "--semilla", "2", "--obstaculos", "15",
                        "--robot", "--salida", str(salida)],
                       capture_output=True, text=True, timeout=60)
    assert r.returncode == 0, r.stderr
    assert float(re.search(r"\(MuJoCo\): ([\d.]+) m", r.stdout).group(1)) >= 0.35
    modelo = mujoco.MjModel.from_xml_path(str(salida))
    obstaculos = [i for i in range(modelo.ngeom) if modelo.geom(i).name.startswith("obstaculo_")]
    assert len(obstaculos) == 15 and modelo.nu == 2
