#!/usr/bin/env python3
"""Envía una trayectoria al controlador de trayectorias y espera el resultado.

Cliente de la acción control_msgs/action/FollowJointTrajectory de
joint_trajectory_controller: tres puntos con su instante de llegada
(time_from_start). Al terminar compara la posición final con la pedida.

    ros2 run ex_4_1_urdf_a_mjcf enviar_trayectoria.py
"""
import sys
import time

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

PUNTOS = [((0.6, -0.4), 1.5), ((0.9, -1.2), 3.0), ((0.2, -0.6), 4.5)]   # (q, t) en rad y s


def main() -> int:
    rclpy.init()
    nodo = rclpy.create_node("enviar_trayectoria")
    ultimo = {}
    nodo.create_subscription(JointState, "/joint_states",
                             lambda m: ultimo.update(zip(m.name, m.position)), 10)
    cliente = ActionClient(nodo, FollowJointTrajectory,
                           "/controlador_trayectoria/follow_joint_trajectory")
    if not cliente.wait_for_server(timeout_sec=30.0):
        print("FALLO: no hay servidor de la acción")
        return 1

    objetivo = FollowJointTrajectory.Goal()
    objetivo.trajectory.joint_names = ["hombro", "codo"]
    for q, t in PUNTOS:
        objetivo.trajectory.points.append(JointTrajectoryPoint(
            positions=list(q), time_from_start=Duration(sec=int(t), nanosec=int((t % 1) * 1e9))))

    t0 = time.monotonic()
    aceptado = cliente.send_goal_async(objetivo)
    rclpy.spin_until_future_complete(nodo, aceptado)
    resultado = aceptado.result().get_result_async()
    rclpy.spin_until_future_complete(nodo, resultado)
    for _ in range(20):                       # leer el estado final
        rclpy.spin_once(nodo, timeout_sec=0.05)
    final = PUNTOS[-1][0]
    error = max(abs(ultimo["hombro"] - final[0]), abs(ultimo["codo"] - final[1]))
    codigo = resultado.result().result.error_code    # 0 = SUCCESSFUL
    print(f"resultado error_code={codigo}  duración={time.monotonic() - t0:.2f} s (reloj)  "
          f"q final=({ultimo['hombro']:.4f}, {ultimo['codo']:.4f})  error={error:.4f} rad")
    nodo.destroy_node()
    rclpy.shutdown()
    return 0 if codigo == 0 and error < 0.02 else 1


if __name__ == "__main__":
    sys.exit(main())
