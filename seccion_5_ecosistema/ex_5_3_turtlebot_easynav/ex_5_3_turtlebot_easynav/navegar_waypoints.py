"""Ejemplo 5.3 — Envía una lista de waypoints a EasyNav y espera el resultado.

EasyNav no usa acciones: su GoalManager se controla con mensajes
easynav_interfaces/NavigationControl en el topic /easynav_control
(REQUEST → ACCEPT → FEEDBACK… → FINISHED | FAILED). Aquí se usa el cliente
Python oficial, ``easynav_goalmanager_py.GoalManagerClient``
(paquete easynav_support_py), que lleva esa máquina de estados.

Un único REQUEST lleva TODOS los waypoints en un nav_msgs/Goals: el GoalManager
los recorre en orden y quita cada uno de la lista al alcanzarlo.

Al terminar compara la última pose de /pose_real (verdad del simulador) con el
último waypoint y sale con código 0 si la navegación acabó en FINISHED.

Uso:
    ros2 run ex_5_3_turtlebot_easynav navegar_waypoints --ros-args \
        -p waypoints:="[0.0, -2.3, 2.3, 2.3]"
"""
import math
import sys
import time

import rclpy
from easynav_goalmanager_py import ClientState, GoalManagerClient
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Goals
from rclpy.node import Node

from ex_5_3_turtlebot_easynav.cinematica import quat_yaw

FINALES = {ClientState.NAVIGATION_FINISHED, ClientState.NAVIGATION_FAILED,
           ClientState.NAVIGATION_REJECTED, ClientState.NAVIGATION_CANCELLED,
           ClientState.ERROR}


def construir_goals(xy: list[float], stamp, inicio=(-2.3, -2.3)) -> Goals:
    """Goals en el marco map; cada waypoint mira en la dirección con la que se llega a él."""
    puntos = [(xy[i], xy[i + 1]) for i in range(0, len(xy), 2)]
    goals = Goals()
    goals.header.frame_id, goals.header.stamp = "map", stamp
    previo = inicio
    for x, y in puntos:
        yaw = math.atan2(y - previo[1], x - previo[0])
        p = PoseStamped()
        p.header = goals.header
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        (p.pose.orientation.w, p.pose.orientation.x,
         p.pose.orientation.y, p.pose.orientation.z) = quat_yaw(yaw)
        goals.goals.append(p)
        previo = (x, y)
    return goals


class NavegarWaypoints(Node):

    def __init__(self):
        super().__init__("navegar_waypoints")
        self.xy = list(self.declare_parameter(
            "waypoints", [1.0, -1.0, -1.0, 1.0, 2.3, 2.3]).value)
        self.timeout = self.declare_parameter("timeout", 240.0).value
        self.cliente = GoalManagerClient(self)
        self.real = None
        self.create_subscription(PoseStamped, "pose_real",
                                 lambda m: setattr(self, "real", m), 10)

    def ejecutar(self) -> int:
        log = self.get_logger()
        # Espera a que el GoalManager esté emparejado en los dos sentidos.
        t0 = time.monotonic()
        while not self.cliente.wait_for_server(timeout_sec=1.0):
            if time.monotonic() - t0 > 60:
                log.error("EasyNav no responde en /easynav_control")
                return 2
        goals = construir_goals(self.xy, self.get_clock().now().to_msg())
        log.info(f"Enviando {len(goals.goals)} waypoints")
        self.cliente.send_goals(goals)

        t0, ultimo = time.monotonic(), 0.0
        while rclpy.ok() and self.cliente.get_state() not in FINALES:
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.monotonic() - ultimo > 5.0:
                fb = self.cliente.get_feedback()
                # distance_to_goal: lo que falta hasta el waypoint ACTUAL.
                log.info(f"estado={self.cliente.get_state().name} "
                         f"restante={fb.distance_to_goal:.2f} m")
                ultimo = time.monotonic()
            if time.monotonic() - t0 > self.timeout:
                log.error("Tiempo agotado")
                return 3
        estado = self.cliente.get_state()
        # Unas vueltas más para tener la última pose real.
        for _ in range(10):
            rclpy.spin_once(self, timeout_sec=0.05)
        if self.real is not None:
            p = self.real.pose.position
            error = math.dist((p.x, p.y), (self.xy[-2], self.xy[-1]))
            log.info(f"Resultado: {estado.name}; pose real ({p.x:.2f}, {p.y:.2f}); "
                     f"error al último waypoint {error:.3f} m; "
                     f"tiempo {time.monotonic() - t0:.1f} s")
        return 0 if estado == ClientState.NAVIGATION_FINISHED else 1


def main():
    rclpy.init()
    nodo = NavegarWaypoints()
    codigo = 1
    try:
        codigo = nodo.ejecutar()
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        rclpy.try_shutdown()
    sys.exit(codigo)


if __name__ == "__main__":
    main()
