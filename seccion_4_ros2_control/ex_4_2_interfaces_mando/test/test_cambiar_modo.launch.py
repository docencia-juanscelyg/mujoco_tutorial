"""Test de integración: cambio en caliente posición ↔ esfuerzo (headless).

cambiar_modo debe terminar con OK: error < 0.02 rad en posición (antes y
después), cambios de controlador correctos y caída > 0.3 rad con par cero.
"""
import os
import re
import unittest

os.environ["ROS_DOMAIN_ID"] = "48"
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
    ruta = os.path.join(get_package_share_directory("ex_4_2_interfaces_mando"), "launch",
                        "brazo.launch.py")
    nodo = launch_ros.actions.Node(package="ex_4_2_interfaces_mando", executable="cambiar_modo",
                                   output="screen")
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
        self.assertIn("OK", texto)
        caida = float(re.search(r"cae ([\d.-]+) rad", texto).group(1))
        self.assertGreater(caida, 0.3)
