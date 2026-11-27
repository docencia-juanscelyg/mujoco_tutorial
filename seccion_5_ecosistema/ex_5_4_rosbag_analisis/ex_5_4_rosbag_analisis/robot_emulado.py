"""Ejemplo 5.4 — Brazo de 2 GDL en MuJoCo, en versión "sim" o "real" (emulado).

Los dos ejecutan la misma excitación (analisis.excitacion) y publican:
    /comando       sensor_msgs/JointState  100 Hz  ángulos objetivo
    /joint_states  sensor_msgs/JointState  100 Hz  ángulos y velocidades medidos
con sellos de tiempo simulado que empiezan en 0. Al terminar `duracion`, el nodo
sale (y el launch cierra también `ros2 bag record`).

La variante "real" imita lo que separa un robot de su modelo:
    masas × 1.15, amortiguamiento articular × 2      (modelo imperfecto)
    latencia de actuación de 30 ms                    (bus, drivers)
    ruido de medida gaussiano σ = 0.002 rad           (encoders)
Así se sabe exactamente qué debería encontrar el análisis.

Uso:
    ros2 run ex_5_4_rosbag_analisis robot_emulado --ros-args -p variante:=real
"""
import collections
import os
import time

import mujoco
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time
from rclpy.node import Node
from sensor_msgs.msg import JointState

from ex_5_4_rosbag_analisis.analisis import excitacion

JUNTAS = ["hombro", "codo"]
PERTURBACION = {"masa": 1.15, "amortiguamiento": 2.0, "latencia": 0.030, "ruido": 0.002}


def sello(pasos: int, dt: float) -> Time:
    ns = int(round(pasos * dt * 1e9))
    return Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)


class RobotEmulado(Node):

    def __init__(self):
        super().__init__("robot_emulado")
        self.variante = self.declare_parameter("variante", "sim").value
        self.duracion = self.declare_parameter("duracion", 12.0).value
        self.factor = self.declare_parameter("factor_tiempo_real", 1.0).value
        semilla = self.declare_parameter("semilla", 0).value
        ruta = os.path.join(get_package_share_directory("ex_5_4_rosbag_analisis"), "models",
                            "brazo_vertical.xml")
        self.m = mujoco.MjModel.from_xml_path(ruta)
        self.d = mujoco.MjData(self.m)
        self.real = self.variante == "real"
        if self.real:
            # Cambios en el MjModel ya compilado: valores numéricos, no estructura.
            self.m.body_mass[:] *= PERTURBACION["masa"]
            self.m.body_inertia[:] *= PERTURBACION["masa"]
            self.m.dof_damping[:] *= PERTURBACION["amortiguamiento"]
        self.rng = np.random.default_rng(semilla)
        # Latencia: los mandos pasan por una cola de N pasos antes de llegar a ctrl.
        n_lat = int(round(PERTURBACION["latencia"] / self.m.opt.timestep)) if self.real else 0
        self.cola = collections.deque([excitacion(0.0)] * n_lat)
        self.pub_cmd = self.create_publisher(JointState, "comando", 50)
        self.pub_js = self.create_publisher(JointState, "joint_states", 50)
        # Estado inicial = primer objetivo, para empezar en reposo.
        self.d.qpos[:] = excitacion(0.0)
        mujoco.mj_forward(self.m, self.d)
        self.get_logger().info(f"variante={self.variante}  duración={self.duracion} s")

    def ejecutar(self):
        dt = self.m.opt.timestep
        n_total = int(round(self.duracion / dt))
        inicio = time.monotonic()
        for paso in range(1, n_total + 1):         # pasos enteros (no `while t < T`)
            objetivo = excitacion(self.d.time)
            self.cola.append(objetivo)
            self.d.ctrl[:] = self.cola.popleft()    # sin latencia: el propio objetivo
            mujoco.mj_step(self.m, self.d)
            if paso % 5 == 0:                       # 100 Hz
                stamp = sello(paso, dt)
                self.publicar(self.pub_cmd, stamp, objetivo, None)
                q = self.d.qpos.copy()
                if self.real:
                    q += self.rng.normal(0.0, PERTURBACION["ruido"], q.shape)
                self.publicar(self.pub_js, stamp, q, self.d.qvel)
            espera = paso * dt / self.factor - (time.monotonic() - inicio)
            if espera > 0:
                time.sleep(espera)
        self.get_logger().info("Excitación terminada")

    @staticmethod
    def publicar(pub, stamp, posicion, velocidad):
        msg = JointState()
        msg.header.stamp = stamp
        msg.name = JUNTAS
        msg.position = [float(v) for v in posicion]
        if velocidad is not None:
            msg.velocity = [float(v) for v in velocidad]
        pub.publish(msg)


def main():
    rclpy.init()
    nodo = RobotEmulado()
    time.sleep(1.0)        # que `ros2 bag record` descubra los topics antes de empezar
    try:
        nodo.ejecutar()
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
