"""Tests de las funciones puras de geometria.py (sin ROS)."""
import math
import os

import mujoco
import numpy as np
import pytest

from ex_3_3_sensores_ros import geometria as g

MODELO = os.path.join(os.path.dirname(__file__), "..", "models", "mesa_sensores.xml")


def test_pose_optica_mira_hacia_abajo():
    # Cámara cenital de MuJoCo (identidad): su eje óptico (+Z ROS) debe apuntar a −Z del mundo.
    _, q = g.pose_optica(np.zeros(3), np.eye(3).flatten())
    rot = np.zeros(9)
    mujoco.mju_quat2Mat(rot, q)
    assert rot.reshape(3, 3) @ [0, 0, 1] == pytest.approx([0, 0, -1])
    assert rot.reshape(3, 3) @ [0, 1, 0] == pytest.approx([0, -1, 0])   # y óptica: abajo en imagen


def test_retroproyectar_optico_centro():
    p = g.retroproyectar_optico(np.array([319.5]), np.array([239.5]), np.array([2.0]),
                                500, 500, 320, 240)
    assert p[0] == pytest.approx([0, 0, 2])


def test_matriz_k():
    assert g.matriz_k(500, 320, 240) == [500, 0, 320, 0, 500, 240, 0, 0, 1]


def test_barrido_laser_ve_el_distractor():
    m = mujoco.MjModel.from_xml_path(MODELO)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    # El distractor verde (caja de 3 cm) está en (−0.3, 0.15): desde el lidar en (−0.6, 0)
    # está a atan2(0.15, 0.3) = 26.6° y a ~0.335 m del centro (cara a ~0.30 m).
    angulo = math.atan2(0.15, 0.3)
    r = g.barrido_laser(m, d, "lidar", np.array([angulo]), 3.0)[0]
    assert 0.28 < r < 0.34
    assert np.isinf(g.barrido_laser(m, d, "lidar", np.array([math.radians(-85)]), 0.5)[0])
