#!/usr/bin/env python3
"""Comprueba el sensor F/T de muñeca en varias posturas estáticas.

Para cada postura: manda la posición, espera el reposo y compara el
WrenchStamped de /fuerza_muneca (marco del mundo) con la estática de la herramienta:
    F = +m·g·ẑ                       (el antebrazo sostiene la herramienta)
    τ = (p_cdm − p_site) × F         (p_cdm y p_site con MuJoCo en la postura medida)
Código 0 si el error es < 1 % en todas las posturas.

    ros2 run ex_4_4_plugin_fuerza verificar_fuerza.py
"""
import os
import sys
import time

import mujoco
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import WrenchStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

POSTURAS = [(0.0, 0.0), (0.5, -1.0), (-0.4, 1.2)]
MASA, G = 0.5, 9.81


def esperado(q):
    ruta = os.path.join(get_package_share_directory("ex_4_4_plugin_fuerza"), "mjcf", "escena.xml")
    m = mujoco.MjModel.from_xml_path(ruta)
    d = mujoco.MjData(m)
    d.qpos[[m.joint("hombro").qposadr[0], m.joint("codo").qposadr[0]]] = q
    mujoco.mj_kinematics(m, d)
    mujoco.mj_comPos(m, d)
    fuerza = np.array([0.0, 0.0, MASA * G])
    brazo = d.body("herramienta").xipos - d.site("muneca").xpos       # site → centro de masas
    return fuerza, np.cross(brazo, fuerza)


def main() -> int:
    rclpy.init()
    nodo = rclpy.create_node("verificar_fuerza")
    q, wrench = {}, {}
    nodo.create_subscription(JointState, "/joint_states", lambda m: q.update(zip(m.name, m.position)), 10)
    nodo.create_subscription(WrenchStamped, "/fuerza_muneca", lambda m: wrench.update(w=m.wrench), 10)
    pub = nodo.create_publisher(Float64MultiArray, "/control_posicion/commands", 10)
    t0 = time.monotonic()
    while (len(q) < 2 or not wrench) and time.monotonic() - t0 < 30:
        rclpy.spin_once(nodo, timeout_sec=0.05)
    peor = 0.0
    for objetivo in POSTURAS:
        t0 = time.monotonic()
        while time.monotonic() - t0 < 4.0:
            pub.publish(Float64MultiArray(data=list(objetivo)))
            rclpy.spin_once(nodo, timeout_sec=0.02)
        w = wrench["w"]
        f = np.array([w.force.x, w.force.y, w.force.z])
        t = np.array([w.torque.x, w.torque.y, w.torque.z])
        f_esp, t_esp = esperado([q["hombro"], q["codo"]])
        error = max(np.linalg.norm(f - f_esp) / np.linalg.norm(f_esp),
                    np.linalg.norm(t - t_esp) / max(np.linalg.norm(t_esp), 1e-3))
        peor = max(peor, error)
        print(f"q=({q['hombro']:+.2f}, {q['codo']:+.2f})  F=({f[0]:+.3f}, {f[1]:+.3f}, {f[2]:+.3f}) N  "
              f"τ=({t[0]:+.4f}, {t[1]:+.4f}, {t[2]:+.4f}) N·m  τ esperado y={t_esp[1]:+.4f}  "
              f"error={100 * error:.2f} %")
    nodo.destroy_node()
    rclpy.shutdown()
    return 0 if peor < 0.01 else 1


if __name__ == "__main__":
    sys.exit(main())
