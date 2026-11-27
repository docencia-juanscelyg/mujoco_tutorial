"""Test de integración de los servicios (solo interfaces ROS).

1. anadir_objeto ×2 → ~/objetos tiene 2 poses y caen hasta el suelo.
2. pausar(true) → /clock deja de avanzar; pausar(false) → vuelve a avanzar.
3. reiniciar → ~/objetos vacío y el tiempo vuelve a empezar desde 0.
"""
import os
import time
import unittest

os.environ["ROS_DOMAIN_ID"] = "46"
os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"

import launch  # noqa: E402
import launch_ros.actions  # noqa: E402
import launch_testing  # noqa: E402
import launch_testing.actions  # noqa: E402
import launch_testing.util  # noqa: E402
import pytest  # noqa: E402
import rclpy  # noqa: E402
from geometry_msgs.msg import PoseArray  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402
from std_srvs.srv import SetBool, Trigger  # noqa: E402


@pytest.mark.launch_test
def generate_test_description():
    nodo = launch_ros.actions.Node(package="ex_3_4_servicios_sim",
                                   executable="simulador_servicios", output="screen")
    return launch.LaunchDescription([nodo, launch_testing.util.KeepAliveProc(),
                                     launch_testing.actions.ReadyToTest()])


class TestServicios(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.n = rclpy.create_node("test_servicios")
        cls.reloj, cls.objetos = [], []
        cls.n.create_subscription(Clock, "/clock",
                                  lambda m: cls.reloj.append(m.clock.sec + m.clock.nanosec * 1e-9), 10)
        cls.n.create_subscription(PoseArray, "/simulador_servicios/objetos", cls.objetos.append, 10)
        cls.anadir = cls.n.create_client(Trigger, "/simulador_servicios/anadir_objeto")
        cls.reiniciar = cls.n.create_client(Trigger, "/simulador_servicios/reiniciar")
        cls.pausar = cls.n.create_client(SetBool, "/simulador_servicios/pausar")

    @classmethod
    def tearDownClass(cls):
        cls.n.destroy_node()
        rclpy.shutdown()

    def _spin(self, s):
        t0 = time.monotonic()
        while time.monotonic() - t0 < s:
            rclpy.spin_once(self.n, timeout_sec=0.02)

    def _llamar(self, cliente, peticion):
        self.assertTrue(cliente.wait_for_service(timeout_sec=20))
        futuro = cliente.call_async(peticion)
        rclpy.spin_until_future_complete(self.n, futuro, timeout_sec=10)
        self.assertTrue(futuro.result().success)
        return futuro.result()

    def test_servicios(self):
        # 1. añadir
        self._llamar(self.anadir, Trigger.Request())
        self._llamar(self.anadir, Trigger.Request())
        self._spin(2.0)
        poses = self.objetos[-1].poses
        self.assertEqual(len(poses), 2)
        self.assertTrue(all(abs(p.position.z - 0.05) < 0.005 for p in poses))
        # 2. pausa
        self._llamar(self.pausar, SetBool.Request(data=True))
        self._spin(0.3)
        self.reloj.clear()
        self._spin(1.0)
        self.assertEqual(self.reloj, [], "en pausa no debe publicarse /clock")
        self._llamar(self.pausar, SetBool.Request(data=False))
        self._spin(0.5)
        self.assertGreater(len(self.reloj), 10)
        # 3. reiniciar
        self._llamar(self.reiniciar, Trigger.Request())
        self.reloj.clear()
        self._spin(0.5)
        self.assertEqual(len(self.objetos[-1].poses), 0)
        self.assertLess(self.reloj[0], 0.5, "el tiempo debe empezar de nuevo cerca de 0")
