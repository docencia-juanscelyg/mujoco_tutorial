"""Tests unitarios de las funciones puras de comprobaciones.py e informe.py."""
from tutorial_diag.comprobaciones import (comprobar_rmw, resumen_pytest,
                                          resumen_test_result, version_apt_coincide)
from tutorial_diag.informe import generar_markdown
from tutorial_diag.resultado import AVISO, FALLO, OK, Resultado


def test_version_apt():
    assert version_apt_coincide("0.1.2-2resolute.20261106.001128", "0.1.2")
    assert not version_apt_coincide("0.1.3-1resolute", "0.1.2")


def test_comprobar_rmw():
    cyclone = "rmw_cyclonedds_cpp"
    assert comprobar_rmw(cyclone, cyclone, True).estado == OK
    # Sin la variable, ROS usaría Fast DDS: es FALLO y el detalle dice qué exportar.
    r = comprobar_rmw(None, cyclone, True)
    assert r.estado == FALLO and "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" in r.detalle
    assert comprobar_rmw("rmw_fastrtps_cpp", cyclone, True).estado == FALLO
    r = comprobar_rmw(cyclone, cyclone, False)
    assert r.estado == FALLO and "ros-rolling-rmw-cyclonedds-cpp" in r.detalle


def test_resumen_test_result():
    assert resumen_test_result("Summary: 7 tests, 1 error, 2 failures, 0 skipped") == (7, 3)
    assert resumen_test_result("nada") is None


def test_resumen_pytest():
    assert resumen_pytest("3 failed, 4 passed in 0.21s") == (7, 3)
    assert resumen_pytest("9 passed in 0.51s") == (9, 0)
    assert resumen_pytest("1 failed, 2 passed, 1 error in 1s") == (4, 2)
    assert resumen_pytest("nada") is None


def test_markdown():
    res = [Resultado("Sistema", "Ubuntu", OK, "26.04"),
           Resultado("Sistema", "GPU", AVISO, "a|b"),
           Resultado("Python", "venv", FALLO, "no")]
    md = generar_markdown(res, {"fecha": "2026-11-26T12:00", "Equipo": "pc"})
    assert md.startswith("# Informe de diagnóstico")
    assert "## Sistema" in md and "## Python" in md
    assert "**NO LISTO**" in md
    assert "a\\|b" in md, "los | del detalle deben escaparse para no romper la tabla"


def test_markdown_listo():
    md = generar_markdown([Resultado("Sistema", "Ubuntu", OK)], {})
    assert "**LISTO**" in md
