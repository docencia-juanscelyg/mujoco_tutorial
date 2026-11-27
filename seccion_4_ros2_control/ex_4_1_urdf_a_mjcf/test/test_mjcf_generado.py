"""El MJCF generado conserva lo que dice el URDF (masas, joints, límites) y las entradas."""
from pathlib import Path

import mujoco
import pytest

ESCENA = Path(__file__).resolve().parents[1] / "mjcf" / "escena.xml"


@pytest.fixture(scope="module")
def modelo():
    return mujoco.MjModel.from_xml_path(str(ESCENA))


def test_masas_e_inercias_del_urdf(modelo):
    assert modelo.body("brazo").mass[0] == pytest.approx(2.5)
    assert modelo.body("antebrazo").mass[0] == pytest.approx(1.1)
    # Cilindro: I_eje = m r²/2 = 2.5·0.04²/2 = 0.002
    assert min(modelo.body("brazo").inertia) == pytest.approx(0.002)


def test_joints_con_eje_limites_y_amortiguamiento(modelo):
    j = modelo.joint("hombro")
    assert list(j.axis) == pytest.approx([0, -1, 0])
    assert list(j.range) == pytest.approx([-3, 3])
    assert modelo.dof_damping[j.dofadr[0]] == pytest.approx(0.1)


def test_actuadores_de_las_entradas(modelo):
    assert modelo.nu == 2
    assert modelo.actuator("hombro").gainprm[0] == pytest.approx(3000)
    assert modelo.opt.timestep == pytest.approx(0.001)


def test_las_visuales_no_colisionan(modelo):
    visuales = [g for g in range(modelo.ngeom) if modelo.geom_group[g] == 2]
    assert visuales and all(modelo.geom_contype[g] == 0 for g in visuales)
