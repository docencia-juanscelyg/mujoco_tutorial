"""Test de integración: navegación completa por waypoints (headless, interfaces ROS).

Se lanza navegacion.launch.py (simulador + EasyNav) y el nodo navegar_waypoints
con los waypoints por defecto. Criterios:
  1. navegar_waypoints termina con código 0 (EasyNav responde FINISHED) en < 200 s.
  2. La pose REAL final (/pose_real) está a < 0.30 m del último waypoint (2.3, 2.3).
  3. /colisiones = 0: el chasis no ha tocado ningún obstáculo.
  4. Error medio del AMCL (/localizer_node/costmap/pose frente a /pose_real) < 0.10 m.
"""
import math
import os
import time
import unittest

os.environ["ROS_DOMAIN_ID"] = "53"
os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"

import launch  # noqa: E402
import launch_testing  # noqa: E402
import launch_testing.actions  # noqa: E402
import launch_testing.asserts  # noqa: E402
import launch_testing.util  # noqa: E402
import pytest  # noqa: E402
import rclpy  # noqa: E402
from ament_index_python.packages import get_package_share_directory  # noqa: E402
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped  # noqa: E402
from launch.actions import IncludeLaunchDescription, TimerAction  # noqa: E402
from launch.events.process import ProcessExited  # noqa: E402
from launch_ros.actions import Node  # noqa: E402
from std_msgs.msg import UInt32  # noqa: E402


@pytest.mark.launch_test
def generate_test_description():
    ruta = os.path.join(get_package_share_directory("ex_5_3_turtlebot_easynav"), "launch",
                        "navegacion.launch.py")
    navegar = Node(package="ex_5_3_turtlebot_easynav", executable="navegar_waypoints",
                   output="screen", parameters=[{"use_sim_time": True, "timeout": 200.0}])
    return launch.LaunchDescription([
        IncludeLaunchDescription(ruta),
        TimerAction(period=6.0, actions=[navegar]),
        launch_testing.util.KeepAliveProc(),
        launch_testing.actions.ReadyToTest()]), {"navegar": navegar}


class TestNavegacion(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.n = rclpy.create_node("test_navegacion")
        cls.real, cls.errores, cls.col = [None], [], [0]

        def estimada(m):
            if cls.real[0] is not None:
                p, q = cls.real[0].pose.position, m.pose.pose.position
                cls.errores.append(math.dist((p.x, p.y), (q.x, q.y)))

        cls.n.create_subscription(PoseStamped, "/pose_real",
                                  lambda m: cls.real.__setitem__(0, m), 10)
        cls.n.create_subscription(UInt32, "/colisiones",
                                  lambda m: cls.col.__setitem__(0, m.data), 10)
        cls.n.create_subscription(PoseWithCovarianceStamped, "/localizer_node/costmap/pose",
                                  estimada, 10)

    @classmethod
    def tearDownClass(cls):
        cls.n.destroy_node()
        rclpy.shutdown()

    def test_navegacion(self, proc_info, navegar):
        proc_info.assertWaitForStartup(process=navegar, timeout=30)   # lo arranca un TimerAction
        t0 = time.monotonic()
        terminado = False
        while time.monotonic() - t0 < 220 and not terminado:
            rclpy.spin_once(self.n, timeout_sec=0.1)
            terminado = isinstance(proc_info[navegar], ProcessExited)
        proc_info.assertWaitForShutdown(process=navegar, timeout=5)
        for _ in range(20):
            rclpy.spin_once(self.n, timeout_sec=0.05)
        # 1. Resultado de EasyNav
        self.assertEqual(proc_info[navegar].returncode, 0, "EasyNav no devolvió FINISHED")
        # 2. Pose real final
        p = self.real[0].pose.position
        self.assertLess(math.dist((p.x, p.y), (2.3, 2.3)), 0.30)
        # 3. Sin colisiones
        self.assertEqual(self.col[0], 0)
        # 4. Localización
        self.assertGreater(len(self.errores), 50)
        self.assertLess(sum(self.errores) / len(self.errores), 0.10)


@launch_testing.post_shutdown_test()
class TestFinal(unittest.TestCase):

    def test_navegar_sin_error(self, proc_info, navegar):
        launch_testing.asserts.assertExitCodes(proc_info, process=navegar)
