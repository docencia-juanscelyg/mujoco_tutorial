"""Tests del modelo MJCF: lo que MuJoCo ha entendido del XML."""
import mujoco
import numpy as np
import pytest

from modelo import cargar_modelo, id_de, inercia_capsula, masa_capsula


@pytest.fixture(scope="module")
def modelo():
    return cargar_modelo()


def test_tamanos(modelo):
    assert (modelo.nbody, modelo.njnt, modelo.nq, modelo.nv, modelo.nkey) == (3, 2, 2, 2, 1)


def test_valores_heredados_de_default(modelo):
    # damping y armature vienen de la clase "brazo" (childclass del eslabon1).
    assert modelo.dof_damping.tolist() == pytest.approx([0.5, 0.5])
    assert modelo.dof_armature.tolist() == pytest.approx([0.01, 0.01])
    # El eje también viene de la clase: Z.
    assert np.allclose(modelo.jnt_axis, [[0, 0, 1], [0, 0, 1]])


def test_limites_en_radianes(modelo):
    assert modelo.jnt_limited.all()
    assert modelo.jnt_range[0] == pytest.approx([-2.6, 2.6])


def test_inercia_calculada_desde_geometria(modelo):
    b = id_de(modelo, mujoco.mjtObj.mjOBJ_BODY, "eslabon1")
    assert modelo.body_mass[b] == pytest.approx(masa_capsula(0.03, 0.5, 1000), rel=1e-12)
    i_eje, i_perp = inercia_capsula(0.03, 0.5, 1000)
    assert np.sort(modelo.body_inertia[b]) == pytest.approx(np.sort([i_eje, i_perp, i_perp]),
                                                            rel=1e-9)
    assert modelo.body_ipos[b] == pytest.approx([0.25, 0, 0])   # centro de la cápsula


def test_inertial_explicito_manda_sobre_geometria(modelo):
    b = id_de(modelo, mujoco.mjtObj.mjOBJ_BODY, "eslabon2")
    assert modelo.body_mass[b] == pytest.approx(0.8)
    assert np.sort(modelo.body_inertia[b]) == pytest.approx([0.0004, 0.012, 0.012])


def test_id_de_nombre_inexistente(modelo):
    with pytest.raises(KeyError):
        id_de(modelo, mujoco.mjtObj.mjOBJ_BODY, "no_existe")
