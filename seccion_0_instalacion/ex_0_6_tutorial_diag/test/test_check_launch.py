"""Test de integración: ``check --rapido`` genera un informe con todas las secciones.

No exige que todo esté en verde (eso depende de la máquina): exige que el
programa termine, que el informe exista, que tenga todas las secciones y que
ninguna comprobación haya lanzado una excepción ("error interno").
"""
import tempfile
import unittest
from pathlib import Path

import launch
import launch_testing
import launch_testing.actions
import launch_testing.util
import pytest

SALIDA = Path(tempfile.gettempdir()) / "test_tutorial_diag_check.md"


@pytest.mark.launch_test
def generate_test_description():
    SALIDA.unlink(missing_ok=True)
    check = launch.actions.ExecuteProcess(
        cmd=["ros2", "run", "tutorial_diag", "check", "--rapido", "--salida", str(SALIDA)],
        name="check", output="screen")
    return launch.LaunchDescription([check, launch_testing.util.KeepAliveProc(),
                                     launch_testing.actions.ReadyToTest()]), {"check": check}


class TestEspera(unittest.TestCase):
    """Test activo: espera a que check termine (≈ 1 min)."""

    def test_esperar(self, proc_info, check):
        proc_info.assertWaitForShutdown(process=check, timeout=180)


@launch_testing.post_shutdown_test()
class TestInforme(unittest.TestCase):

    def test_informe(self):
        self.assertTrue(SALIDA.exists(), "check no generó el informe")
        md = SALIDA.read_text()
        for seccion in ("Sistema", "Paquetes apt", "Python", "MuJoCo", "Workspace",
                        "Ejemplos Python sin ROS (pytest)", "Paquetes colcon (colcon test)",
                        "Rendimiento"):
            self.assertIn(f"## {seccion}", md)
        self.assertIn("**Veredicto**", md)
        self.assertNotIn("error interno", md, "Alguna comprobación lanzó una excepción")
