"""Ejemplo 3.4 — Simulador con servicios: reiniciar, pausar y añadir objetos.

Servicios (std_srvs, sin interfaces propias):
    ~/reiniciar      std_srvs/Trigger   vuelve a t = 0 y quita los objetos añadidos
    ~/pausar         std_srvs/SetBool   data=true pausa, data=false reanuda
    ~/anadir_objeto  std_srvs/Trigger   suelta una esfera en un punto aleatorio
Publica /clock (cada 10 ms simulados) y ~/objetos (geometry_msgs/PoseArray, 20 Hz).
En pausa no avanza el tiempo: tampoco /clock.

    ros2 run ex_3_4_servicios_sim simulador_servicios
    ros2 service call /simulador_servicios/anadir_objeto std_srvs/srv/Trigger
"""
import os
import threading
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Pose, PoseArray
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from std_srvs.srv import SetBool, Trigger

from ex_3_4_servicios_sim.mundo import Mundo


class SimuladorServicios(Node):

    def __init__(self):
        super().__init__("simulador_servicios")
        ruta = os.path.join(get_package_share_directory("ex_3_4_servicios_sim"), "models", "arena.xml")
        self.mundo = Mundo(ruta, self.declare_parameter("semilla", 0).value)
        # Los servicios corren en el executor y el bucle de física en otro hilo:
        # el cerrojo evita modificar el modelo a mitad de un mj_step.
        self.cerrojo = threading.Lock()
        self.pub_clock = self.create_publisher(Clock, "/clock", 10)
        self.pub_objetos = self.create_publisher(PoseArray, "~/objetos", 10)
        self.create_service(Trigger, "~/reiniciar", self.srv_reiniciar)
        self.create_service(SetBool, "~/pausar", self.srv_pausar)
        self.create_service(Trigger, "~/anadir_objeto", self.srv_anadir)
        self.fin = threading.Event()
        self.hilo = threading.Thread(target=self.bucle, daemon=True)
        self.hilo.start()

    # ------------------------------------------------------------ servicios
    def srv_reiniciar(self, peticion, respuesta):
        with self.cerrojo:
            self.mundo.reiniciar()
        respuesta.success, respuesta.message = True, "mundo reiniciado (t = 0, sin objetos)"
        return respuesta

    def srv_pausar(self, peticion, respuesta):
        with self.cerrojo:
            self.mundo.pausado = peticion.data
        respuesta.success = True
        respuesta.message = "en pausa" if peticion.data else "en marcha"
        return respuesta

    def srv_anadir(self, peticion, respuesta):
        with self.cerrojo:
            nombre = self.mundo.anadir_esfera()
            t = self.mundo.d.time
        respuesta.success, respuesta.message = True, f"{nombre} añadido en t = {t:.3f} s"
        return respuesta

    # ---------------------------------------------------------------- bucle
    def bucle(self):
        inicio, t_simulado = time.monotonic(), 0.0
        while not self.fin.is_set() and rclpy.ok():
            with self.cerrojo:
                dt = self.mundo.m.opt.timestep
                avanzo = self.mundo.paso()
                if avanzo:
                    ms = int(round(self.mundo.d.time * 1000))
                    if ms % 10 == 0:
                        ns = int(round(self.mundo.d.time * 1e9))
                        self.pub_clock.publish(Clock(clock=Time(sec=ns // 10**9, nanosec=ns % 10**9)))
                    if ms % 50 == 0:
                        self.publicar_objetos()
            # Ritmo de tiempo real sobre un contador propio (no sobre d.time, que
            # vuelve a 0 al reiniciar y se congela en pausa).
            t_simulado += dt
            espera = t_simulado - (time.monotonic() - inicio)
            if espera > 0:
                time.sleep(espera)

    def publicar_objetos(self):
        msg = PoseArray()
        msg.header.frame_id = "mundo"
        ns = int(round(self.mundo.d.time * 1e9))
        msg.header.stamp = Time(sec=ns // 10**9, nanosec=ns % 10**9)
        for p in self.mundo.posiciones().values():
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = map(float, p)
            pose.orientation.w = 1.0
            msg.poses.append(pose)
        self.pub_objetos.publish(msg)

    def destroy_node(self):
        self.fin.set()
        self.hilo.join(timeout=2)
        super().destroy_node()


def main():
    rclpy.init()
    nodo = SimuladorServicios()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
