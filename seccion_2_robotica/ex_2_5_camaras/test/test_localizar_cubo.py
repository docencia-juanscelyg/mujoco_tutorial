"""Tests de la cámara simulada: profundidad, retroproyección y localización."""
import math
import re
import subprocess
import sys
from pathlib import Path

import mujoco
import numpy as np
import pytest

import localizar_cubo as l


@pytest.fixture(scope="module")
def entorno():
    modelo = l.cargar()
    datos = mujoco.MjData(modelo)
    renderer = mujoco.Renderer(modelo, l.ALTO, l.ANCHO)
    yield modelo, datos, renderer
    renderer.close()


def test_focal():
    # fovy = 90° → tan(45°) = 1 → f = alto/2
    assert l.focal(90, 480) == pytest.approx(240)


def test_retroproyectar_centro_y_esquina():
    f = l.focal(60, 480)
    p = l.retroproyectar(np.array([319.5]), np.array([239.5]), np.array([2.0]), f, 640, 480)
    assert p[0] == pytest.approx([0, 0, -2])                    # centro: eje óptico (−Z)
    q = l.retroproyectar(np.array([0.0]), np.array([0.0]), np.array([1.0]), f, 640, 480)
    assert q[0][0] < 0 and q[0][1] > 0                          # arriba-izquierda: −X, +Y


def test_profundidad_es_distancia_al_plano(entorno):
    modelo, datos, renderer = entorno
    mujoco.mj_forward(modelo, datos)
    _, prof = l.renderizar(renderer, datos, "cenital")
    # La mesa (z = 0.75) está a 1.95 − 0.75 = 1.2 m del plano de la cámara: el
    # mismo valor cerca del centro y cerca del borde del tablero (no es la
    # distancia euclídea al centro óptico, que sería mayor en el borde).
    assert prof[300, 320] == pytest.approx(1.2, abs=2e-3)
    assert prof[300, 140] == pytest.approx(1.2, abs=2e-3)


def test_segmentacion_ignora_mesa_y_distractores():
    rgb = np.array([[[235, 70, 70], [205, 156, 111], [40, 180, 60], [30, 80, 230]]], np.uint8)
    assert l.segmentar_rojo(rgb).tolist() == [[True, False, False, False]]


def test_error_menor_de_1cm_en_20_posiciones(entorno):
    modelo, datos, renderer = entorno
    for semilla in range(20):
        real = l.colocar_cubo(modelo, datos, semilla)
        estimado, *_ = l.localizar(modelo, datos, renderer)
        assert np.linalg.norm(estimado - real) < 0.01, f"semilla {semilla}"


def test_script(tmp_path):
    r = subprocess.run([sys.executable, str(Path(l.__file__)), "--semillas", "5",
                        "--guardar", str(tmp_path)], capture_output=True, text=True, timeout=120)
    assert r.returncode == 0, r.stderr
    assert float(re.search(r"máximo=([\d.]+) mm", r.stdout).group(1)) < 10.0
    assert {p.name for p in tmp_path.iterdir()} == {"rgb.png", "profundidad.png", "mascara.png"}
