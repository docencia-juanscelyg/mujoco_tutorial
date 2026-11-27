"""Tests del mundo MuJoCo: TB3 adaptado, mapa de ocupación, lidar y odometría.

Sin ROS: usan el generador del 1.5 y el MJCF de ROBOTIS desde el código fuente.
"""
import math
import os
from pathlib import Path

import mujoco
import numpy as np
import pytest

from ex_5_3_turtlebot_easynav import cinematica as ci
from ex_5_3_turtlebot_easynav import mundo_tb3 as mt

AQUI = Path(__file__).resolve()
GENERADOR = AQUI.parents[3] / "seccion_1_fundamentos/ex_1_5_mjspec/generador_escenas.py"
WS = Path(os.environ.get("TUTORIAL_WS", AQUI.parents[5]))
TB3 = WS / "src/Thirdparty/robotis_mujoco_menagerie/robotis_tb3/turtlebot3_burger.xml"
RES = 0.05


@pytest.fixture(scope="module")
def mundo():
    gen = mt.cargar_generador(GENERADOR)
    spec, cfg = mt.construir_mundo(gen, TB3, semilla=3)
    m = spec.compile()
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    return gen, cfg, m, d


def _relacion_rodadura(adaptar: bool) -> float:
    """Velocidad del robot / (ω_rueda · r) con las dos ruedas a 5 rad/s (1 = sin deslizar)."""
    robot = mujoco.MjSpec.from_file(str(TB3))
    if adaptar:
        mt.adaptar_tb3(robot)
    escena = mujoco.MjSpec()
    escena.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    escena.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_PLANE, size=[5, 5, 0.1])
    escena.attach(robot, prefix="r_", frame=escena.worldbody.add_frame())
    m = escena.compile()
    d = mujoco.MjData(m)
    for _ in range(1000):
        d.ctrl[:] = [5, 5]
        mujoco.mj_step(m, d)
    p0 = d.qpos[:2].copy()
    for _ in range(1000):
        d.ctrl[:] = [5, 5]
        mujoco.mj_step(m, d)
    v = np.linalg.norm(d.qpos[:2] - p0) / (1000 * m.opt.timestep)
    return v / (d.joint("r_wheel_left").qvel[0] * mt.RADIO_RUEDA)


def test_tb3_original_desliza_y_adaptado_no():
    assert _relacion_rodadura(False) < 0.85      # rueda loca con μ = 1 y chasis rozando
    assert _relacion_rodadura(True) > 0.97


def test_mapa_inicio_meta_libres_y_obstaculos_ocupados(mundo):
    gen, cfg, m, d = mundo
    rejilla, origen = mt.rasterizar(m, d, cfg.lado, RES)
    assert rejilla[mt.celda(*cfg.inicio, origen, RES)] == 0
    assert rejilla[mt.celda(*cfg.meta, origen, RES)] == 0
    for o in gen.muestrear_obstaculos(cfg, 3):
        assert rejilla[mt.celda(o.x, o.y, origen, RES)] == 100


def test_area_ocupada_frente_a_la_analitica(mundo):
    """El área ocupada del mapa ≈ área de obstáculos + paredes, dilatadas media celda (±10 %)."""
    gen, cfg, m, d = mundo
    rejilla, _ = mt.rasterizar(m, d, cfg.lado, RES)
    medido = (rejilla == 100).sum() * RES ** 2
    dl = RES / 2
    esperado = 0.0
    for g in range(m.ngeom):
        if not mt.es_obstaculo(m.geom(g).name):
            continue
        s = m.geom_size[g]
        if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX:
            esperado += 4 * (s[0] + dl) * (s[1] + dl)
        else:
            esperado += math.pi * (s[0] + dl) ** 2
    # Las paredes se solapan en las esquinas y el margen del mapa las recorta: ±10 %.
    assert medido == pytest.approx(esperado, rel=0.10)


def test_impactos_del_lidar_caen_en_celdas_ocupadas(mundo):
    """Lo que ve el láser coincide con el mapa: ≥ 99 % de los impactos en celdas ocupadas.

    Es la propiedad que necesita el AMCL de EasyNav (cuenta puntos en celdas LETHAL).
    """
    _, cfg, m, d = mundo
    rejilla, origen = mt.rasterizar(m, d, cfg.lado, RES)
    angulos = np.linspace(-math.pi, math.pi, 360, endpoint=False)
    base = m.body(mt.PREFIJO + "base").id
    rangos = mt.barrido_lidar(m, d, mt.PREFIJO + "lidar", angulos, 0.12, 3.5, base)
    s = d.site(mt.PREFIJO + "lidar")
    rot = s.xmat.reshape(3, 3)
    validos = np.isfinite(rangos)
    assert validos.sum() > 200
    aciertos = 0
    for a, r in zip(angulos[validos], rangos[validos]):
        p = s.xpos + rot @ np.array([math.cos(a), math.sin(a), 0.0]) * r
        aciertos += rejilla[mt.celda(p[0], p[1], origen, RES)] == 100
    assert aciertos / validos.sum() >= 0.99


def test_odometria_frente_a_la_verdad(mundo):
    """10 s de maniobra (recta + giro): odometría vs pose real < 2 cm y < 0.05 rad."""
    _, cfg, m, _ = mundo
    d = mujoco.MjData(m)
    odo = ci.OdometriaRuedas(mt.RADIO_RUEDA, mt.SEPARACION_RUEDAS)
    qi = m.joint(mt.PREFIJO + "wheel_left").qposadr[0]
    qd = m.joint(mt.PREFIJO + "wheel_right").qposadr[0]
    for k in range(5000):
        v, w = (0.15, 0.0) if k < 2500 else (0.1, 0.8)
        d.ctrl[:] = ci.ruedas_desde_twist(v, w, mt.RADIO_RUEDA, mt.SEPARACION_RUEDAS, 6.67)
        mujoco.mj_step(m, d)
        if k % 10 == 0:
            odo.actualizar(d.qpos[qi], d.qpos[qd], 10 * m.opt.timestep)
    th0, (x0, y0) = mt.rumbo_inicial(cfg), cfg.inicio
    dx, dy = d.qpos[0] - x0, d.qpos[1] - y0
    x_real = math.cos(th0) * dx + math.sin(th0) * dy        # pose real en el marco odom
    y_real = -math.sin(th0) * dx + math.cos(th0) * dy
    th_real = ci.yaw_de_quat(*d.qpos[3:7]) - th0
    assert math.dist((odo.x, odo.y), (x_real, y_real)) < 0.02
    assert abs(math.remainder(odo.theta - th_real, 2 * math.pi)) < 0.05
