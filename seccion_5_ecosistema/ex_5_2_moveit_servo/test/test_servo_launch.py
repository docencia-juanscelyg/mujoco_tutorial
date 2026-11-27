"""Test de integración de MoveIt Servo (headless, interfaces ROS).

Se lanza servo.launch.py sin visor ni RViz y el nodo teleoperar. Criterios:
  1. teleoperar termina con código 0: el TCP siguió las velocidades pedidas en
     el plano (±20 %) y no bajó del tablero.
  2. Servo publica en /servo_node/status un aviso de colisión (código 4 o 5).
  3. Medido aparte por TF: el TCP nunca baja de z = 0.2 m (tablero) y sí baja
     de 0.25 m (se acercó de verdad a la mesa).
"""
import os
import time
import unittest

os.environ["ROS_DOMAIN_ID"] = "52"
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
from moveit_msgs.msg import ServoStatus  # noqa: E402
from rclpy.time import Time  # noqa: E402
from tf2_ros import Buffer, TransformListener  # noqa: E402


@pytest.mark.launch_test
def generate_test_description():
    ruta = os.path.join(get_package_share_directory("ex_5_2_moveit_servo"), "launch",
                        "servo.launch.py")
    teleoperar = Node(package="ex_5_2_moveit_servo", executable="teleoperar", output="screen",
                      parameters=[{"use_sim_time": True}])
    return launch.LaunchDescription([
        IncludeLaunchDescription(ruta, launch_arguments={
            "headless": "true", "rviz": "false", "teleoperar": "false"}.items()),
        TimerAction(period=6.0, actions=[teleoperar]),
        launch_testing.util.KeepAliveProc(),
        launch_testing.actions.ReadyToTest()]), {"teleoperar": teleoperar}


class TestServo(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.n = rclpy.create_node("test_servo")
        cls.codigos = set()
        cls.n.create_subscription(ServoStatus, "/servo_node/status",
                                  lambda m: cls.codigos.add(m.code), 10)
        cls.tf = Buffer()
        cls.escucha = TransformListener(cls.tf, cls.n)

    @classmethod
    def tearDownClass(cls):
        cls.n.destroy_node()
        rclpy.shutdown()

    def test_servo(self, proc_info, teleoperar):
        proc_info.assertWaitForStartup(process=teleoperar, timeout=30)
        z_tcp = []
        t0 = time.monotonic()
        while time.monotonic() - t0 < 90 and not isinstance(proc_info[teleoperar], ProcessExited):
            rclpy.spin_once(self.n, timeout_sec=0.02)
            try:
                t = self.tf.lookup_transform("panda_link0", "panda_hand", Time())
                z_tcp.append(t.transform.translation.z - 0.1034)
            except Exception:
                pass
        proc_info.assertWaitForShutdown(process=teleoperar, timeout=5)
        self.assertEqual(proc_info[teleoperar].returncode, 0)
        self.assertTrue(self.codigos & {ServoStatus.DECELERATE_FOR_COLLISION,
                                        ServoStatus.HALT_FOR_COLLISION}, f"códigos {self.codigos}")
        self.assertGreater(min(z_tcp), 0.2)
        self.assertLess(min(z_tcp), 0.25)


@launch_testing.post_shutdown_test()
class TestFinal(unittest.TestCase):

    def test_teleoperar_sin_error(self, proc_info, teleoperar):
        launch_testing.asserts.assertExitCodes(proc_info, process=teleoperar)
