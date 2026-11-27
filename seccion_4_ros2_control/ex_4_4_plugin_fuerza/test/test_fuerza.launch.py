"""Test de integración: el plugin publica la estática de la herramienta.

verificar_fuerza.py: F y τ medidos frente a la estática, error < 1 % en 3 posturas.
"""
import os
import re
import unittest

os.environ["ROS_DOMAIN_ID"] = "50"
os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"

import launch  # noqa: E402
import launch_ros.actions  # noqa: E402
import launch_testing  # noqa: E402
import launch_testing.actions  # noqa: E402
import launch_testing.util  # noqa: E402
import pytest  # noqa: E402
from ament_index_python.packages import get_package_share_directory  # noqa: E402
from launch.actions import IncludeLaunchDescription  # noqa: E402


@pytest.mark.launch_test
def generate_test_description():
    ruta = os.path.join(get_package_share_directory("ex_4_4_plugin_fuerza"), "launch",
                        "brazo.launch.py")
    nodo = launch_ros.actions.Node(package="ex_4_4_plugin_fuerza",
                                   executable="verificar_fuerza.py", output="screen")
    return launch.LaunchDescription([
        IncludeLaunchDescription(ruta, launch_arguments={"headless": "true"}.items()),
        nodo, launch_testing.util.KeepAliveProc(), launch_testing.actions.ReadyToTest(),
    ]), {"nodo": nodo}


class TestEspera(unittest.TestCase):

    def test_esperar(self, proc_info, nodo):
        proc_info.assertWaitForShutdown(process=nodo, timeout=90)


@launch_testing.post_shutdown_test()
class TestResultado(unittest.TestCase):

    def test_resultado(self, proc_output, proc_info, nodo):
        texto = "".join(o.text.decode() for o in proc_output[nodo])
        self.assertEqual(proc_info[nodo].returncode, 0, texto)
        errores = [float(e) for e in re.findall(r"error=([\d.]+) %", texto)]
        self.assertEqual(len(errores), 3, texto)
        self.assertTrue(all(e < 1.0 for e in errores))
