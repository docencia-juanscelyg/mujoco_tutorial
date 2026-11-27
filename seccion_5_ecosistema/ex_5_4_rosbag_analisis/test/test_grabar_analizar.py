"""Test de integración: graba las dos variantes con ros2 bag y las analiza (caja negra).

Ejecuta dos veces grabar.launch.py (sim y real) en un directorio temporal y
luego analizar_bags, y comprueba en su salida:
  - 1200 mensajes por topic a 100 Hz en cada bag;
  - retardo 30 ± 10 ms (latencia inyectada en el "real");
  - el RMSE baja más de la mitad al compensar el retardo;
  - ruido estimado 2 mrad ± 50 % (σ inyectada 0.002 rad);
  - la figura PNG existe.
"""
import os
import re
import subprocess

import pytest

ENTORNO = {**os.environ, "ROS_DOMAIN_ID": "54", "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}


def grabar(variante, destino):
    r = subprocess.run(["ros2", "launch", "ex_5_4_rosbag_analisis", "grabar.launch.py",
                        f"variante:={variante}", f"bag:={destino}"],
                       env=ENTORNO, capture_output=True, text=True, timeout=60)
    assert destino.exists(), r.stdout[-2000:] + r.stderr[-2000:]


@pytest.fixture(scope="module")
def salida(tmp_path_factory):
    d = tmp_path_factory.mktemp("bags")
    grabar("sim", d / "sim")
    grabar("real", d / "real")
    r = subprocess.run(["ros2", "run", "ex_5_4_rosbag_analisis", "analizar_bags",
                        str(d / "sim"), str(d / "real"), "--figura", str(d / "fig.png")],
                       env=ENTORNO, capture_output=True, text=True, timeout=60)
    assert r.returncode == 0, r.stderr
    return r.stdout, d


def test_bags_completas(salida):
    texto, _ = salida
    for variante in ("sim", "real"):
        m = re.search(rf"{variante}\s*: (\d+) joint_states, (\d+) comandos, .*\(([\d.]+) Hz\)", texto)
        assert m, texto
        assert int(m.group(1)) >= 1150 and int(m.group(2)) >= 1150
        assert float(m.group(3)) == pytest.approx(100.0, abs=1.0)


@pytest.mark.parametrize("junta", ["hombro", "codo"])
def test_metricas(salida, junta):
    texto, _ = salida
    m = re.search(rf"{junta}\s+([\d.]+)mr\s+(\d+)ms\s+([\d.]+)mr\s+([\d.]+)mr", texto)
    assert m, texto
    rmse, retardo, rmse_comp, ruido = (float(g) for g in m.groups())
    assert retardo == pytest.approx(30, abs=10)
    assert rmse_comp < rmse / 2
    assert ruido == pytest.approx(2.0, rel=0.5)


def test_figura(salida):
    _, d = salida
    assert (d / "fig.png").stat().st_size > 10_000
