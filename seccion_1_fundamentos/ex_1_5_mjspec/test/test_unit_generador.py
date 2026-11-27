"""Tests del generador de escenas: reproducibilidad, reglas y acoplamiento del robot."""
import math

import mujoco
import pytest

import generador_escenas as g

CFG = g.ConfigEscena()


def test_misma_semilla_misma_escena():
    assert g.generar(CFG, 5).to_xml() == g.generar(CFG, 5).to_xml()


def test_semillas_distintas_escenas_distintas():
    assert g.generar(CFG, 5).to_xml() != g.generar(CFG, 6).to_xml()


@pytest.mark.parametrize("semilla", range(10))
def test_reglas_de_colocacion(semilla):
    obstaculos = g.muestrear_obstaculos(CFG, semilla)
    assert len(obstaculos) == CFG.n_obstaculos
    for i, o in enumerate(obstaculos):
        assert g.es_valido(o, obstaculos[:i], CFG)                      # recinto y pasillos
        for zona in (CFG.inicio, CFG.meta):
            assert math.dist((o.x, o.y), zona) >= CFG.radio_libre + o.radio


@pytest.mark.parametrize("semilla", range(5))
def test_mujoco_confirma_la_holgura(semilla):
    modelo = g.generar(CFG, semilla).compile()
    assert g.distancia_minima_obstaculos(modelo) >= CFG.holgura - 1e-9


def test_demasiados_obstaculos_lanza_error():
    with pytest.raises(RuntimeError):
        g.muestrear_obstaculos(g.ConfigEscena(n_obstaculos=200, max_intentos=2000), 0)


def test_xml_generado_se_puede_volver_a_cargar(tmp_path):
    spec = g.generar(CFG, 1, robot=True)
    modelo = spec.compile()
    fichero = tmp_path / "escena.xml"
    fichero.write_text(spec.to_xml())
    recargado = mujoco.MjModel.from_xml_path(str(fichero))
    assert (recargado.ngeom, recargado.nbody, recargado.nu) == (modelo.ngeom, modelo.nbody,
                                                               modelo.nu)


def test_robot_acoplado_en_el_inicio_y_avanza_hacia_la_meta():
    modelo = g.generar(CFG, 1, robot=True).compile()
    datos = mujoco.MjData(modelo)
    mujoco.mj_forward(modelo, datos)
    assert modelo.nu == 2 and modelo.actuator(0).name == "robot_rueda_izq"
    chasis = datos.body("robot_chasis")
    assert chasis.xpos[:2] == pytest.approx(CFG.inicio, abs=1e-9)
    distancia_0 = math.dist(chasis.xpos[:2], CFG.meta)
    datos.ctrl[:] = [5.0, 5.0]                       # las dos ruedas hacia delante
    for _ in range(int(1.0 / modelo.opt.timestep)):
        mujoco.mj_step(modelo, datos)
    assert datos.warning[mujoco.mjtWarning.mjWARN_BADQACC].number == 0
    avance = distancia_0 - math.dist(datos.body("robot_chasis").xpos[:2], CFG.meta)
    assert 0.1 < avance < 0.25                       # ≈ 0.2 m/s (5 rad/s · 0.04 m) durante 1 s
