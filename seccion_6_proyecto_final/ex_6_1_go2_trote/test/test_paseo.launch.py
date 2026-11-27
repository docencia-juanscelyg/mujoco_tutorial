"""Test de integración del Go2 con ROS (headless, interfaces ROS).

Lanza go2.launch.py sin visor y el nodo paseo, que manda el recorrido por
/cmd_vel. Criterios:
  1. paseo termina con código 0 (sus criterios: recto > 1.5 m, curva > 2.5 rad,
     parado al final, cuerpo siempre > 0.2 m).
  2. Medido aparte en /odom: la altura del cuerpo no baja de 0.2 m y la
     posición final está a más de 1.5 m del origen.
  3. /joint_states publica las 12 articulaciones a ~100 Hz (tiempo simulado).
"""
import math
import os
import time
import unittest

os.environ["ROS_DOMAIN_ID"] = "61"
os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"

import launch  # noqa: E402
import launch_testing  # noqa: E402
import launch_testing.actions  # noqa: E402
import launch_testing.asserts  # noqa: E402
import launch_testing.util  # noqa: E402
import pytest  # noqa: E402
import rclpy  # noqa: E402
from ament_index_python.packages import get_package_share_directory  # noqa: E402
from launch.actions import IncludeLaunchDescription, TimerAction  # noqa: E402
from launch.events.process import ProcessExited  # noqa: E402
from launch_ros.actions import Node  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402


@pytest.mark.launch_test
def generate_test_description():
    ruta = os.path.join(get_package_share_directory("ex_6_1_go2_trote"), "launch", "go2.launch.py")
    paseo = Node(package="ex_6_1_go2_trote", executable="paseo", output="screen")
    return launch.LaunchDescription([
        IncludeLaunchDescription(ruta, launch_arguments={"visor": "false"}.items()),
        TimerAction(period=1.0, actions=[paseo]),
        launch_testing.util.KeepAliveProc(),
        launch_testing.actions.ReadyToTest()]), {"paseo": paseo}


class TestPaseo(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.n = rclpy.create_node("test_paseo")
        cls.odom, cls.js = [], []
        cls.n.create_subscription(Odometry, "/odom", cls.odom.append, 50)
        cls.n.create_subscription(JointState, "/joint_states", cls.js.append, 50)

    @classmethod
    def tearDownClass(cls):
        cls.n.destroy_node()
        rclpy.shutdown()

    def test_paseo(self, proc_info, paseo):
        proc_info.assertWaitForStartup(process=paseo, timeout=30)
        t0 = time.monotonic()
        while time.monotonic() - t0 < 60 and not isinstance(proc_info[paseo], ProcessExited):
            rclpy.spin_once(self.n, timeout_sec=0.05)
        proc_info.assertWaitForShutdown(process=paseo, timeout=5)
        self.assertEqual(proc_info[paseo].returncode, 0)
        z = [o.pose.pose.position.z for o in self.odom]
        self.assertGreater(min(z), 0.2)
        p = self.odom[-1].pose.pose.position
        self.assertGreater(math.hypot(p.x, p.y), 1.5)
        self.assertEqual(len(self.js[-1].name), 12)
        sellos = [m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for m in self.js]
        self.assertAlmostEqual((len(sellos) - 1) / (sellos[-1] - sellos[0]), 100.0, delta=2.0)


@launch_testing.post_shutdown_test()
class TestFinal(unittest.TestCase):

    def test_paseo_sin_error(self, proc_info, paseo):
        launch_testing.asserts.assertExitCodes(proc_info, process=paseo)
