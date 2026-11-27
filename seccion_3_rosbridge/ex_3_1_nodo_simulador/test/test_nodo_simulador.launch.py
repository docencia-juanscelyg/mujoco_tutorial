"""Test de integración del nodo simulador (headless, solo interfaces ROS).

1. /clock avanza en múltiplos exactos de 1 ms (paso fijo).
2. /joint_states llega con sellos separados exactamente 10 ms de tiempo simulado.
3. En tiempo real (factor 1), /joint_states llega a ≈100 Hz de reloj de pared.
4. Un mando en /comandos mueve el brazo hacia el objetivo.
"""
import os
import time
import unittest

os.environ["ROS_DOMAIN_ID"] = "43"
os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"

import launch  # noqa: E402
import launch_ros.actions  # noqa: E402
import launch_testing  # noqa: E402
import launch_testing.actions  # noqa: E402
import launch_testing.util  # noqa: E402
import pytest  # noqa: E402
import rclpy  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import Float64MultiArray  # noqa: E402


@pytest.mark.launch_test
def generate_test_description():
    nodo = launch_ros.actions.Node(package="ex_3_1_nodo_simulador", executable="nodo_simulador",
                                   parameters=[{"factor_tiempo_real": 1.0}], output="screen")
    return launch.LaunchDescription([nodo, launch_testing.util.KeepAliveProc(),
                                     launch_testing.actions.ReadyToTest()])


def ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class TestNodoSimulador(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.nodo = rclpy.create_node("test_simulador")
        cls.relojes, cls.estados, cls.llegadas = [], [], []
        cls.nodo.create_subscription(Clock, "/clock", lambda m: cls.relojes.append(ns(m.clock)),
                                     qos_profile_sensor_data)
        cls.nodo.create_subscription(
            JointState, "/joint_states",
            lambda m: (cls.estados.append(m), cls.llegadas.append(time.monotonic())), 100)
        cls.pub = cls.nodo.create_publisher(Float64MultiArray, "/comandos", 10)

    @classmethod
    def tearDownClass(cls):
        cls.nodo.destroy_node()
        rclpy.shutdown()

    def _spin(self, segundos):
        t0 = time.monotonic()
        while time.monotonic() - t0 < segundos:
            rclpy.spin_once(self.nodo, timeout_sec=0.01)

    def test_simulador(self):
        t0 = time.monotonic()
        while not self.estados and time.monotonic() - t0 < 20:
            rclpy.spin_once(self.nodo, timeout_sec=0.05)
        self.assertTrue(self.estados, "no llega /joint_states")
        self.relojes.clear(); self.estados.clear(); self.llegadas.clear()
        self._spin(3.0)

        # 1. /clock en múltiplos exactos de 1 ms (puede perder mensajes: best effort)
        difs = [b - a for a, b in zip(self.relojes, self.relojes[1:])]
        self.assertGreater(len(difs), 100)
        self.assertTrue(all(d > 0 and d % 1_000_000 == 0 for d in difs), difs[:20])
        # 2. sellos de /joint_states separados 10 ms exactos
        sellos = [ns(m.header.stamp) for m in self.estados]
        difs_estado = {b - a for a, b in zip(sellos, sellos[1:])}
        self.assertEqual(difs_estado, {10_000_000})
        self.assertEqual(self.estados[0].name, ["hombro", "codo"])
        # 3. ≈100 Hz de reloj de pared en tiempo real
        frecuencia = (len(self.llegadas) - 1) / (self.llegadas[-1] - self.llegadas[0])
        self.assertTrue(85 < frecuencia < 115, f"{frecuencia:.1f} Hz")
        # 4. el mando mueve el brazo
        for _ in range(20):
            self.pub.publish(Float64MultiArray(data=[0.5, -0.5]))
            self._spin(0.1)
        self._spin(1.0)
        q = self.estados[-1].position
        self.assertLess(abs(q[0] - 0.5), 0.1, q)
        self.assertLess(abs(q[1] + 0.5), 0.1, q)
