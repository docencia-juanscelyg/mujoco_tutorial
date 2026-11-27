"""Test de integración: mujoco_ros2_control + joint_trajectory_controller (headless).

Lanza brazo.launch.py sin ventana y ejecuta enviar_trayectoria.py:
la acción debe terminar con éxito y el brazo, quedar a < 0.02 rad del último punto.
"""
import os
import re
import unittest

os.environ["ROS_DOMAIN_ID"] = "47"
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
    ruta = os.path.join(get_package_share_directory("ex_4_1_urdf_a_mjcf"), "launch", "brazo.launch.py")
    cliente = launch_ros.actions.Node(package="ex_4_1_urdf_a_mjcf",
                                      executable="enviar_trayectoria.py", output="screen")
    return launch.LaunchDescription([
        IncludeLaunchDescription(ruta, launch_arguments={"headless": "true"}.items()),
        cliente, launch_testing.util.KeepAliveProc(), launch_testing.actions.ReadyToTest(),
    ]), {"cliente": cliente}


class TestEspera(unittest.TestCase):

    def test_esperar(self, proc_info, cliente):
        proc_info.assertWaitForShutdown(process=cliente, timeout=90)


@launch_testing.post_shutdown_test()
class TestResultado(unittest.TestCase):

    def test_resultado(self, proc_output, proc_info, cliente):
        texto = "".join(o.text.decode() for o in proc_output[cliente])
        self.assertEqual(proc_info[cliente].returncode, 0, texto)
        error = float(re.search(r"error=([\d.]+) rad", texto).group(1))
        self.assertLess(error, 0.02)
