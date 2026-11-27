"""Test de integración: el TF de robot_state_publisher coincide con MuJoCo.

Arranca rviz.launch.py sin RViz y ejecuta verificar_tf (5 s de tiempo
simulado moviendo el brazo). Exige código 0 y error máximo < 1 mm.
"""
import os
import re
import unittest

os.environ["ROS_DOMAIN_ID"] = "44"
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
    ruta = os.path.join(get_package_share_directory("ex_3_2_tf_rviz"), "launch", "rviz.launch.py")
    verificador = launch_ros.actions.Node(package="ex_3_2_tf_rviz", executable="verificar_tf",
                                          parameters=[{"use_sim_time": True}], output="screen")
    return launch.LaunchDescription([
        IncludeLaunchDescription(ruta, launch_arguments={"rviz": "false"}.items()),
        verificador, launch_testing.util.KeepAliveProc(), launch_testing.actions.ReadyToTest(),
    ]), {"verificador": verificador}


class TestEspera(unittest.TestCase):

    def test_esperar(self, proc_info, verificador):
        proc_info.assertWaitForShutdown(process=verificador, timeout=60)


@launch_testing.post_shutdown_test()
class TestResultado(unittest.TestCase):

    def test_resultado(self, proc_output, proc_info, verificador):
        texto = "".join(o.text.decode() for o in proc_output[verificador])
        self.assertEqual(proc_info[verificador].returncode, 0, texto)
        m = re.search(r"muestras=(\d+) error medio=(\S+) m máximo=(\S+) m", texto)
        self.assertIsNotNone(m, texto)
        self.assertGreater(int(m.group(1)), 50)
        self.assertLess(float(m.group(3)), 1e-3)
