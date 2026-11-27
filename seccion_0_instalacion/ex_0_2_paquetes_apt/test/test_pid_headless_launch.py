"""Test de integración de ``pid_headless.launch.py`` (headless, solo interfaces ROS).

Arranca el launch y comprueba, como lo haría cualquier cliente ROS:
  1. /joint_states llega en menos de 30 s;
  2. su frecuencia (header.stamp, tiempo de simulación) está en [45, 55] Hz;
  3. contiene joint1 y joint2;
  4. al mandar [0.5, -0.5] rad, el error baja de 0.05 rad en menos de 10 s.
  5. ``ros2 run ex_0_2_paquetes_apt verificar_joint_states`` imprime "OK ..." y sale con 0.
"""
import os
import subprocess
import time
import unittest

# Aislar la prueba ANTES de importar rclpy: dominio DDS propio y descubrimiento
# limitado a esta máquina, para no ver otros robots ni otros tests.
os.environ["ROS_DOMAIN_ID"] = "42"
os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"

import launch  # noqa: E402
import launch_testing  # noqa: E402
import launch_testing.actions  # noqa: E402
import launch_testing.util  # noqa: E402
import pytest  # noqa: E402
import rclpy  # noqa: E402
from ament_index_python.packages import get_package_share_directory  # noqa: E402
from launch.actions import IncludeLaunchDescription  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import Float64MultiArray  # noqa: E402

from ex_0_2_paquetes_apt.utilidades import (  # noqa: E402
    error_maximo, frecuencia_media, stamp_a_segundos)

OBJETIVO = {"joint1": 0.5, "joint2": -0.5}


@pytest.mark.launch_test
def generate_test_description():
    ruta = os.path.join(get_package_share_directory("ex_0_2_paquetes_apt"), "launch", "pid_headless.launch.py")
    return launch.LaunchDescription([
        IncludeLaunchDescription(ruta),
        # KeepAliveProc mantiene vivo el launch hasta que terminen los tests.
        launch_testing.util.KeepAliveProc(),
        launch_testing.actions.ReadyToTest(),
    ])


class TestSimulacion(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.nodo = rclpy.create_node("test_ex_0_2")
        cls.msgs: list[JointState] = []
        cls.nodo.create_subscription(JointState, "/joint_states", cls.msgs.append, 50)
        cls.pub = cls.nodo.create_publisher(
            Float64MultiArray, "/position_controller/commands", 10)

    @classmethod
    def tearDownClass(cls):
        cls.nodo.destroy_node()
        rclpy.shutdown()

    def _spin(self, segundos, hasta=None):
        """Procesa callbacks durante ``segundos`` o hasta que ``hasta()`` sea cierto."""
        t0 = time.monotonic()
        while time.monotonic() - t0 < segundos:
            rclpy.spin_once(self.nodo, timeout_sec=0.05)
            if hasta and hasta():
                return True
        return False

    def test_simulacion(self):
        # 1. Llegan mensajes
        llego = self._spin(30.0, hasta=lambda: len(self.msgs) > 0)
        self.assertTrue(llego, "no llega /joint_states en 30 s: ¿arranca la demo de "
                               "mujoco_ros2_control_demos? Revisa el log del launch")
        # 2. Frecuencia en tiempo de simulación
        self.msgs.clear()
        self._spin(3.0)
        f = frecuencia_media([stamp_a_segundos(m.header.stamp) for m in self.msgs])
        self.assertTrue(45.0 <= f <= 55.0, f"frecuencia {f:.1f} Hz fuera de [45, 55]")
        # 3. Articulaciones
        nombres = set(self.msgs[-1].name)
        self.assertTrue({"joint1", "joint2"} <= nombres, f"faltan articulaciones: {nombres}")
        # 4. Seguimiento de un objetivo
        err = float("inf")
        t0 = time.monotonic()
        while time.monotonic() - t0 < 10.0:
            self.pub.publish(Float64MultiArray(data=list(OBJETIVO.values())))
            self._spin(0.1)
            ultimo = self.msgs[-1]
            err = error_maximo(ultimo.name, ultimo.position, OBJETIVO)
            if err < 0.05:
                break
        self.assertLess(err, 0.05, f"error {err:.3f} rad tras 10 s mandando {OBJETIVO}")
        # 5. El nodo verificador del ejemplo, ejecutado como lo haría el usuario
        r = subprocess.run(
            ["ros2", "run", "ex_0_2_paquetes_apt", "verificar_joint_states",
             "--duracion", "3"], capture_output=True, text=True, timeout=60)
        self.assertEqual(r.returncode, 0,
                         f"verificar_joint_states salió con {r.returncode}: "
                         f"{r.stdout.strip()} {r.stderr.strip()[-300:]}")
        self.assertRegex(r.stdout, r"(?m)^OK frecuencia=")
