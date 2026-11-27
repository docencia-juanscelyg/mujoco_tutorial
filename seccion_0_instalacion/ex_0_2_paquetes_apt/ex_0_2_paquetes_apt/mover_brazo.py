"""Nodo que manda una posición al brazo de mujoco_ros2_control_demos.

Requiere un robot en marcha:
    ros2 launch ex_0_2_paquetes_apt robot_basico.launch.py [headless:=true]

Uso:
    ros2 run ex_0_2_paquetes_apt mover_brazo --q1 0.5 --q2 -0.5

Qué ocurre por debajo:
  - El simulador lo ejecuta ``ros2_control_node``: no hay un «nodo de MuJoCo».
    MuJoCo hace de *hardware* de ros2_control (plugin MujocoSystemInterface).
  - El controlador ``position_controller`` (ForwardCommandController) escucha
    ``/position_controller/commands`` y reenvía los valores a joint1 y joint2.
  - ``joint_state_broadcaster`` publica el estado simulado en ``/joint_states``.

El nodo manda el objetivo una y otra vez hasta que el error baja de la
tolerancia, o hasta agotar el tiempo.
"""
import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from ex_0_2_paquetes_apt.utilidades import error_maximo


class MoverBrazo(Node):
    """Publica el objetivo y guarda el último ``JointState`` recibido."""

    def __init__(self, q1: float, q2: float):
        super().__init__("mover_brazo")
        self.objetivo = {"joint1": q1, "joint2": q2}
        self.ultimo: JointState | None = None
        # Float64MultiArray: un valor por articulación, en el orden que define
        # la configuración del controlador (joint1, joint2).
        self.pub = self.create_publisher(Float64MultiArray, "/position_controller/commands", 10)
        self.create_subscription(JointState, "/joint_states", self._al_recibir_estado, 10)

    def _al_recibir_estado(self, msg: JointState):
        self.ultimo = msg

    def mandar(self):
        self.pub.publish(Float64MultiArray(data=[self.objetivo["joint1"],
                                                 self.objetivo["joint2"]]))

    def error(self) -> float | None:
        """Error máximo actual en rad, o None si aún no ha llegado ningún estado."""
        if self.ultimo is None:
            return None
        return error_maximo(self.ultimo.name, self.ultimo.position, self.objetivo)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Mueve joint1/joint2 del robot de demo")
    parser.add_argument("--q1", type=float, default=0.5, help="objetivo joint1 (rad)")
    parser.add_argument("--q2", type=float, default=-0.5, help="objetivo joint2 (rad)")
    parser.add_argument("--tolerancia", type=float, default=0.05, help="rad")
    parser.add_argument("--timeout", type=float, default=20.0, help="s (reloj de pared)")
    # remove_ros_args quita los argumentos --ros-args ... que añade ros2 run/launch.
    args = parser.parse_args(rclpy.utilities.remove_ros_args(argv or sys.argv)[1:])

    rclpy.init()
    nodo = MoverBrazo(args.q1, args.q2)
    t0 = time.monotonic()
    ok = False
    while time.monotonic() - t0 < args.timeout:
        rclpy.spin_once(nodo, timeout_sec=0.1)   # procesa los callbacks pendientes
        # Se repite el mando: si este nodo arranca antes de que el controlador
        # esté activo, el primer mensaje se perdería.
        nodo.mandar()
        err = nodo.error()
        if err is not None and err < args.tolerancia:
            ok = True
            break
    msg = (f"objetivo alcanzado en {time.monotonic() - t0:.2f} s (error {err:.4f} rad)"
           if ok else f"NO se alcanzó el objetivo en {args.timeout} s (error={nodo.error()})")
    nodo.get_logger().info(msg)
    nodo.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
