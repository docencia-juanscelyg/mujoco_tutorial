"""Test de integración: el controlador propio se comporta como un muelle de rigidez K.

verificar_rigidez.py: en equilibrio K·(q_ref − q) = g(q) con error < 3 %.
"""
import os
import re
import unittest

os.environ["ROS_DOMAIN_ID"] = "49"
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
    ruta = os.path.join(get_package_share_directory("ex_4_3_controlador_impedancia"), "launch",
                        "impedancia.launch.py")
    nodo = launch_ros.actions.Node(package="ex_4_3_controlador_impedancia",
                                   executable="verificar_rigidez.py", output="screen")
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
        error = float(re.search(r"error relativo=([\d.]+) %", texto).group(1))
        self.assertLess(error, 3.0)
