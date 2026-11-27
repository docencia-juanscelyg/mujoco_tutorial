"""Test de integración de los sensores (headless, solo interfaces ROS).

1. /imu: ω_z ≈ 0.5 rad/s (velocidad de la plataforma) y |a| ≈ √(g² + (ω²r)²).
2. /scan: 181 rayos; algún rayo detecta objetos sobre la mesa (< 1.2 m).
3. /camara/image_raw: 640×480 rgb8 a ≥ 4 Hz de tiempo simulado.
4. /cubo/estimado (detector) a menos de 1 cm de /cubo/pose (verdad del simulador).
"""
import math
import os
import time
import unittest

os.environ["ROS_DOMAIN_ID"] = "45"
os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"

import launch  # noqa: E402
import launch_testing  # noqa: E402
import launch_testing.actions  # noqa: E402
import launch_testing.util  # noqa: E402
import pytest  # noqa: E402
import rclpy  # noqa: E402
from ament_index_python.packages import get_package_share_directory  # noqa: E402
from geometry_msgs.msg import PointStamped, PoseStamped  # noqa: E402
from launch.actions import IncludeLaunchDescription  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import Image, Imu, LaserScan  # noqa: E402


@pytest.mark.launch_test
def generate_test_description():
    ruta = os.path.join(get_package_share_directory("ex_3_3_sensores_ros"), "launch",
                        "sensores.launch.py")
    return launch.LaunchDescription([
        IncludeLaunchDescription(ruta, launch_arguments={"semilla": "3"}.items()),
        launch_testing.util.KeepAliveProc(), launch_testing.actions.ReadyToTest()])


class TestSensores(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.n = rclpy.create_node("test_sensores")
        cls.imu, cls.scan, cls.img, cls.est, cls.real = [], [], [], [], []
        cls.n.create_subscription(Imu, "/imu", cls.imu.append, qos_profile_sensor_data)
        cls.n.create_subscription(LaserScan, "/scan", cls.scan.append, qos_profile_sensor_data)
        cls.n.create_subscription(Image, "/camara/image_raw", cls.img.append, 5)
        cls.n.create_subscription(PointStamped, "/cubo/estimado", cls.est.append, 10)
        cls.n.create_subscription(PoseStamped, "/cubo/pose", cls.real.append, 10)

    @classmethod
    def tearDownClass(cls):
        cls.n.destroy_node()
        rclpy.shutdown()

    def test_sensores(self):
        t0 = time.monotonic()
        while (len(self.est) < 5 or len(self.img) < 10) and time.monotonic() - t0 < 60:
            rclpy.spin_once(self.n, timeout_sec=0.05)
        self.assertGreaterEqual(len(self.est), 5, "el detector no publica /cubo/estimado")
        # 1. IMU
        w = [m.angular_velocity.z for m in self.imu[-50:]]
        self.assertAlmostEqual(sum(w) / len(w), 0.5, delta=0.02)
        a = self.imu[-1].linear_acceleration
        esperado = math.hypot(9.81, 0.5 ** 2 * 0.06)
        self.assertAlmostEqual(math.sqrt(a.x ** 2 + a.y ** 2 + a.z ** 2), esperado, delta=0.05)
        # 2. Scan
        s = self.scan[-1]
        self.assertEqual(len(s.ranges), 181)
        self.assertLess(min(s.ranges), 1.2)
        # 3. Cámara
        i = self.img[-1]
        self.assertEqual((i.width, i.height, i.encoding), (640, 480, "rgb8"))
        sellos = [m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for m in self.img]
        self.assertGreaterEqual((len(sellos) - 1) / (sellos[-1] - sellos[0]), 4.0)
        # 4. Detector frente a la verdad
        p, r = self.est[-1].point, self.real[-1].pose.position
        error = math.dist((p.x, p.y, p.z), (r.x, r.y, r.z))
        self.assertLess(error, 0.01, f"error {error * 1000:.1f} mm")
