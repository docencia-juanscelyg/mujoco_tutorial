"""Tests unitarios de ``parsear_resumen`` (singular, plural y sin resumen) y ``ficheros_con_fallos``."""
import pytest

from ex_0_5_ros2_control_fuente.tests_fuente import ficheros_con_fallos, parsear_resumen


def test_plural():
    assert parsear_resumen("Summary: 120 tests, 2 errors, 3 failures, 4 skipped") == {
        "tests": 120, "errors": 2, "failures": 3, "skipped": 4}


def test_singular():
    assert parsear_resumen("Summary: 1 test, 1 error, 1 failure, 0 skipped") == {
        "tests": 1, "errors": 1, "failures": 1, "skipped": 0}


def test_sin_resumen():
    with pytest.raises(ValueError):
        parsear_resumen("nada que ver")


def test_ficheros_con_fallos():
    texto = ("build/p/test_results/p/a.gtest.xml: 5 tests, 1 error, 0 failures, 0 skipped\n"
             "build/p/test_results/p/b.gtest.xml: 3 tests, 0 errors, 0 failures, 0 skipped\n"
             "build/q/test_results/q/c.xunit.xml: 2 tests, 0 errors, 2 failures, 0 skipped\n"
             "Summary: 10 tests, 1 error, 2 failures, 0 skipped\n")
    assert ficheros_con_fallos(texto) == [
        "build/p/test_results/p/a.gtest.xml: 5 tests, 1 error, 0 failures, 0 skipped",
        "build/q/test_results/q/c.xunit.xml: 2 tests, 0 errors, 2 failures, 0 skipped"]
    assert ficheros_con_fallos("Summary: 1 test, 0 errors, 0 failures, 0 skipped") == []
