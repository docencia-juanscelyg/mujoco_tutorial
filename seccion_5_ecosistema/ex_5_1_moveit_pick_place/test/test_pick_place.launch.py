"""Test de integración del pick & place (headless, solo interfaces ROS).

Se lanza pick_place.launch.py sin visor ni RViz (MuJoCo + ros2_control + move_group
+ nodo pick_place) y se observa el cubo en /estado_objetos, la pose que publica
el plugin FreeJointStatePublisher desde MuJoCo:
  1. El cubo sube más de 10 cm sobre su altura inicial: se ha agarrado de verdad.
  2. Acaba a < 2 cm del destino (0.5, 0.2), a la altura inicial ± 5 mm (sobre la mesa).
  3. Queda quieto: se mueve < 1 mm en el último segundo.
  4. El brazo vuelve a "ready": |q − q_ready| < 0.02 rad en todas las joints.
"""
import math
import os
import time
import unittest

os.environ["ROS_DOMAIN_ID"] = "51"
os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"

import launch  # noqa: E402
import launch_testing  # noqa: E402
import launch_testing.actions  # noqa: E402
import launch_testing.util  # noqa: E402
import pytest  # noqa: E402
import rclpy  # noqa: E402
from ament_index_python.packages import get_package_share_directory  # noqa: E402
from launch.actions import IncludeLaunchDescription  # noqa: E402
from mujoco_ros2_control_msgs.msg import FreeJointStateArray  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402

DESTINO = (0.5, 0.2)
READY = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]


@pytest.mark.launch_test
def generate_test_description():
    ruta = os.path.join(get_package_share_directory("ex_5_1_moveit_pick_place"), "launch",
                        "pick_place.launch.py")
    return launch.LaunchDescription([
        IncludeLaunchDescription(ruta, launch_arguments={"headless": "true",
                                                         "rviz": "false"}.items()),
        launch_testing.util.KeepAliveProc(),
        launch_testing.actions.ReadyToTest()])


class TestPickPlace(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.n = rclpy.create_node("test_pick_place")
        cls.cubo, cls.q = [], {}

        def objetos(msg):
            for o in msg.free_joints:
                if o.name == "cubo":
                    p = o.pose.pose.position
                    cls.cubo.append((time.monotonic(), p.x, p.y, p.z))

        cls.n.create_subscription(FreeJointStateArray, "/estado_objetos", objetos, 10)
        cls.n.create_subscription(JointState, "/joint_states",
                                  lambda m: cls.q.update(zip(m.name, m.position)), 10)

    @classmethod
    def tearDownClass(cls):
        cls.n.destroy_node()
        rclpy.shutdown()

    def en_destino_y_quieto(self) -> bool:
        if len(self.cubo) < 30:
            return False
        t, x, y, z = self.cubo[-1]
        hace_1s = [c for c in self.cubo if t - c[0] <= 1.0]
        quieto = max(math.dist(c[1:], (x, y, z)) for c in hace_1s) < 0.001
        return quieto and math.dist((x, y), DESTINO) < 0.02

    def brazo_en_ready(self) -> bool:
        return all(abs(self.q.get(f"panda_joint{i + 1}", 99) - r) < 0.02
                   for i, r in enumerate(READY))

    def test_pick_place(self):
        t0 = time.monotonic()
        while time.monotonic() - t0 < 200:
            rclpy.spin_once(self.n, timeout_sec=0.05)
            if self.en_destino_y_quieto() and self.brazo_en_ready():
                break
        self.assertGreater(len(self.cubo), 0, "no llega /estado_objetos")
        z0 = self.cubo[0][3]
        # 1. Agarrado y elevado
        self.assertGreater(max(c[3] for c in self.cubo) - z0, 0.10)
        # 2. En el destino, sobre la mesa
        _, x, y, z = self.cubo[-1]
        self.assertLess(math.dist((x, y), DESTINO), 0.02, f"cubo en ({x:.3f}, {y:.3f})")
        self.assertLess(abs(z - z0), 0.005)
        # 3. Quieto
        self.assertTrue(self.en_destino_y_quieto())
        # 4. Brazo en ready
        self.assertTrue(self.brazo_en_ready(), f"q = {self.q}")


@launch_testing.post_shutdown_test()
class TestFinal(unittest.TestCase):

    def test_procesos_terminan(self, proc_info):
        # Al cerrar el launch, todos los procesos deben haber terminado.
        for info in proc_info:
            self.assertIsNotNone(info.returncode)
