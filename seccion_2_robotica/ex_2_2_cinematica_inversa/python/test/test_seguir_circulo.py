"""Tests del seguimiento con mink (Panda de Menagerie)."""
import re
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

import seguir_circulo_mink as s


@pytest.fixture(scope="module")
def modelo():
    return s.cargar_panda()


def test_site_tcp_anadido(modelo):
    assert modelo.site("tcp").id >= 0


def test_objetivo_es_un_circulo(modelo):
    import mujoco
    seguidor = s.SeguidorCirculo(modelo)
    seguidor.reiniciar(mujoco.MjData(modelo))
    puntos = np.array([seguidor.objetivo(t) for t in np.linspace(0, s.PERIODO, 50)])
    radios = np.linalg.norm(puntos - seguidor.centro, axis=1)
    assert radios == pytest.approx(s.RADIO)
    assert np.ptp(puntos[:, 0]) < 1e-12          # plano YZ: x constante


def test_ik_cinematica_error_menor_que_5mm(modelo):
    assert s.seguir(modelo, dinamico=False).max() < 0.005


def test_con_dinamica_aparece_el_retraso_de_los_servos(modelo):
    cinematico = s.seguir(modelo, dinamico=False)
    dinamico = s.seguir(modelo, dinamico=True)
    assert dinamico.max() > cinematico.max()
    assert dinamico.max() < 0.05                  # sigue el círculo, con unos cm de retraso


def test_script():
    r = subprocess.run([sys.executable, str(Path(s.__file__))], capture_output=True, text=True,
                       timeout=120)
    assert r.returncode == 0, r.stderr
    errores = dict(re.findall(r"(\w+): error máximo=([\d.]+) mm", r.stdout))
    assert float(errores["cinemático"]) < 5.0
