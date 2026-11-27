"""Tests unitarios de ``parsear_resumen`` (singular, plural y sin resumen)."""
import pytest

from ex_0_5_ros2_control_fuente.tests_fuente import parsear_resumen


def test_plural():
    assert parsear_resumen("Summary: 120 tests, 2 errors, 3 failures, 4 skipped") == {
        "tests": 120, "errors": 2, "failures": 3, "skipped": 4}


def test_singular():
    assert parsear_resumen("Summary: 1 test, 1 error, 1 failure, 0 skipped") == {
        "tests": 1, "errors": 1, "failures": 1, "skipped": 0}


def test_sin_resumen():
    with pytest.raises(ValueError):
        parsear_resumen("nada que ver")
