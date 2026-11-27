#!/usr/bin/env python3
"""Comprueba que el robot se comporta como un muelle articular de rigidez K.

1. Manda la referencia q_ref y espera a que el brazo se pare.
2. Lee la postura de equilibrio q (/joint_states).
3. Calcula con MuJoCo, en ese MISMO modelo, el par de gravedad g(q)
   (qfrc_bias con q̇ = 0).
4. En equilibrio el muelle sostiene la gravedad: K·(q_ref − q) = g(q).
   Imprime ambos lados y el error relativo; código 0 si es < 3 %.

    ros2 run ex_4_3_controlador_impedancia verificar_rigidez.py
"""
import os
import sys
import time

import mujoco
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

Q_REF = [0.5, -0.5]
RIGIDEZ = np.array([150.0, 60.0])           # la del YAML de controladores


def gravedad(q) -> np.ndarray:
    """g(q) del brazo del 4.2 con MuJoCo: qfrc_bias con velocidad nula."""
    ruta = os.path.join(get_package_share_directory("ex_4_2_interfaces_mando"), "mjcf", "escena.xml")
    m = mujoco.MjModel.from_xml_path(ruta)
    d = mujoco.MjData(m)
    d.qpos[[m.joint("hombro").qposadr[0], m.joint("codo").qposadr[0]]] = q
    mujoco.mj_forward(m, d)
    return d.qfrc_bias[[m.joint("hombro").dofadr[0], m.joint("codo").dofadr[0]]].copy()


def main() -> int:
    rclpy.init()
    nodo = rclpy.create_node("verificar_rigidez")
    estado = {}
    nodo.create_subscription(JointState, "/joint_states",
                             lambda m: estado.update(zip(m.name, zip(m.position, m.velocity))), 10)
    pub = nodo.create_publisher(Float64MultiArray, "/impedancia/referencia", 10)
    t0 = time.monotonic()
    while len(estado) < 2 and time.monotonic() - t0 < 30:
        rclpy.spin_once(nodo, timeout_sec=0.05)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 5.0:                  # mandar y esperar el reposo
        pub.publish(Float64MultiArray(data=Q_REF))
        rclpy.spin_once(nodo, timeout_sec=0.02)
    q = np.array([estado["hombro"][0], estado["codo"][0]])
    qd = np.array([estado["hombro"][1], estado["codo"][1]])
    muelle = RIGIDEZ * (np.array(Q_REF) - q)
    g = gravedad(q)
    error = np.max(np.abs(muelle - g)) / np.max(np.abs(g))
    print(f"q_ref={Q_REF}  q equilibrio=({q[0]:.4f}, {q[1]:.4f})  |q̇|={np.abs(qd).max():.4f}")
    print(f"K·(q_ref−q)=({muelle[0]:.3f}, {muelle[1]:.3f}) N·m   g(q)=({g[0]:.3f}, {g[1]:.3f}) N·m   "
          f"error relativo={100 * error:.2f} %")
    nodo.destroy_node()
    rclpy.shutdown()
    return 0 if error < 0.03 and np.abs(qd).max() < 0.01 else 1


if __name__ == "__main__":
    sys.exit(main())
