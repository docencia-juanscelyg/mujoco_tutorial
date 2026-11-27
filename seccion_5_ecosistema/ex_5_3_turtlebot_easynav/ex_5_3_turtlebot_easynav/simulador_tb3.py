"""Ejemplo 5.3 — TurtleBot3 en MuJoCo con las interfaces que espera EasyNav.

Un hilo avanza la física (paso de 2 ms) al ritmo del reloj de pared multiplicado
por ``factor_tiempo_real`` y publica, con sellos de tiempo simulado:

    /clock                    rosgraph_msgs/Clock        100 Hz
    /odom                     nav_msgs/Odometry           50 Hz  (encoders de las ruedas)
    TF odom → base_footprint                              50 Hz
    /scan                     sensor_msgs/LaserScan       10 Hz  (360 rayos, mj_multiRay)
    /pose_real                geometry_msgs/PoseStamped   10 Hz  (verdad, marco map)
    /colisiones               std_msgs/UInt32             10 Hz  (pasos con el chasis tocando algo)
    <topic_mapa>              nav_msgs/OccupancyGrid      1 vez, transient_local
    TF estáticos base_footprint → base_link → base_scan

y se suscribe a ``cmd_vel_stamped`` (geometry_msgs/TwistStamped), que es lo que
publica el controlador de EasyNav con ``use_cmd_vel_stamped: true``.

El marco "map" coincide con el mundo de MuJoCo; "odom" nace en la pose inicial
del robot. La transformación map → odom la publica el localizador AMCL de EasyNav.

Uso:
    ros2 run ex_5_3_turtlebot_easynav simulador_tb3 --ros-args -p semilla:=3
"""
import math
import os
import threading
import time
from pathlib import Path

import mujoco
import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_msgs.msg import UInt32
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from ex_5_3_turtlebot_easynav import cinematica as ci
from ex_5_3_turtlebot_easynav import mundo_tb3 as mt

PAQUETE = "ex_5_3_turtlebot_easynav"
ANGULOS = np.linspace(-math.pi, math.pi, 360, endpoint=False)   # 1° como el LDS-01
ALCANCE_MIN, ALCANCE_MAX = 0.12, 3.5
RESOLUCION_MAPA = 0.05
W_MAX = 6.67          # rad/s, ctrlrange de las ruedas en el MJCF de ROBOTIS
TIMEOUT_CMD = 0.5     # s simulados sin órdenes → parar


def ruta_tb3_por_defecto() -> Path:
    """MJCF del TB3 en src/Thirdparty, localizado desde TUTORIAL_WS o desde install/."""
    ws = os.environ.get("TUTORIAL_WS")
    raiz = Path(ws) if ws else Path(get_package_prefix(PAQUETE)).parents[1]
    return raiz / "src/Thirdparty/robotis_mujoco_menagerie/robotis_tb3/turtlebot3_burger.xml"


def tiempo_ros(pasos: int, dt: float) -> Time:
    ns = int(round(pasos * dt * 1e9))
    return Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)


def transformacion(stamp, padre, hijo, x, y, z, quat) -> TransformStamped:
    t = TransformStamped()
    t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, padre, hijo
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (
        float(x), float(y), float(z))
    (t.transform.rotation.w, t.transform.rotation.x,
     t.transform.rotation.y, t.transform.rotation.z) = map(float, quat)
    return t


class SimuladorTB3(Node):

    def __init__(self):
        super().__init__("simulador_tb3")
        semilla = self.declare_parameter("semilla", 3).value
        n_obst = self.declare_parameter("obstaculos", 12).value
        self.factor = self.declare_parameter("factor_tiempo_real", 1.0).value
        ruta = self.declare_parameter("ruta_tb3", "").value or str(ruta_tb3_por_defecto())
        topic_mapa = self.declare_parameter(
            "topic_mapa", "/maps_manager_node/costmap/incoming_map").value

        # --- Mundo: escena del 1.5 + TB3 adaptado --------------------------------
        generador = mt.cargar_generador(
            Path(get_package_share_directory(PAQUETE)) / "escena" / "generador_escenas.py")
        spec, self.cfg = mt.construir_mundo(generador, Path(ruta), semilla, n_obst)
        self.m = spec.compile()
        self.d = mujoco.MjData(self.m)
        mujoco.mj_forward(self.m, self.d)
        self.get_logger().info(f"Escena semilla={semilla}: ngeom={self.m.ngeom}, nu={self.m.nu}")

        # Índices que se usan en cada paso.
        self.qi = self.m.joint(mt.PREFIJO + "wheel_left").qposadr[0]
        self.qd = self.m.joint(mt.PREFIJO + "wheel_right").qposadr[0]
        self.base = self.m.body(mt.PREFIJO + "base").id
        self.geoms_robot = {g for g in range(self.m.ngeom)
                            if self.m.body_rootid[self.m.geom_bodyid[g]] == self.base}
        self.suelo = self.m.geom("suelo").id
        self.odom = ci.OdometriaRuedas(mt.RADIO_RUEDA, mt.SEPARACION_RUEDAS)
        self.cmd = (0.0, 0.0)
        self.t_cmd = -math.inf
        self.colisiones = 0
        self.pasos = 0
        self.lock = threading.Lock()

        # --- Interfaces ROS --------------------------------------------------------
        self.pub_clock = self.create_publisher(Clock, "/clock", 10)
        self.pub_odom = self.create_publisher(Odometry, "odom", 20)
        # RELIABLE (no qos_profile_sensor_data): el sensors_node de EasyNav pide RELIABLE y
        # con un publicador BEST_EFFORT la conexión no se establece (FAQ #35).
        self.pub_scan = self.create_publisher(LaserScan, "scan", 10)
        self.pub_real = self.create_publisher(PoseStamped, "pose_real", 10)
        self.pub_col = self.create_publisher(UInt32, "colisiones", 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.pub_mapa = self.create_publisher(OccupancyGrid, topic_mapa, latched)
        self.create_subscription(TwistStamped, "cmd_vel_stamped", self.al_recibir_cmd, 10)
        self.tf = TransformBroadcaster(self)
        self.tf_estatico = StaticTransformBroadcaster(self)

        self.publicar_estaticos()
        self.publicar_mapa()
        self.fin = threading.Event()
        self.hilo = threading.Thread(target=self.bucle, daemon=True)
        self.hilo.start()

    # ------------------------------------------------------------- arranque
    def publicar_estaticos(self):
        stamp = tiempo_ros(0, self.m.opt.timestep)
        self.tf_estatico.sendTransform([
            # El cuerpo "base" del MJCF está a ras de suelo: base_link = base_footprint.
            transformacion(stamp, "base_footprint", "base_link", 0, 0, 0, (1, 0, 0, 0)),
            transformacion(stamp, "base_link", "base_scan", *mt.POS_LIDAR, (1, 0, 0, 0))])

    def publicar_mapa(self):
        """El mapa se genera de la propia escena y se entrega a EasyNav.

        CostmapMapsManager escucha <nodo>/<plugin>/incoming_map con QoS
        transient_local: aunque arranque después, recibe el último mapa.
        """
        rejilla, origen = mt.rasterizar(self.m, self.d, self.cfg.lado, RESOLUCION_MAPA)
        msg = OccupancyGrid()
        msg.header.frame_id = "map"
        msg.info.resolution = RESOLUCION_MAPA
        msg.info.height, msg.info.width = rejilla.shape
        msg.info.origin.position.x, msg.info.origin.position.y = origen
        msg.info.origin.orientation.w = 1.0
        msg.data = rejilla.ravel().tolist()          # fila a fila, desde abajo
        self.pub_mapa.publish(msg)

    # ------------------------------------------------------------- órdenes
    def al_recibir_cmd(self, msg: TwistStamped):
        with self.lock:
            self.cmd = (msg.twist.linear.x, msg.twist.angular.z)
            self.t_cmd = self.d.time

    # ------------------------------------------------------------- bucle
    def bucle(self):
        dt = self.m.opt.timestep
        inicio = time.monotonic()
        while not self.fin.is_set() and rclpy.ok():
            with self.lock:
                v, w = self.cmd if self.d.time - self.t_cmd < TIMEOUT_CMD else (0.0, 0.0)
                self.d.ctrl[:] = ci.ruedas_desde_twist(
                    v, w, mt.RADIO_RUEDA, mt.SEPARACION_RUEDAS, W_MAX)
                mujoco.mj_step(self.m, self.d)
                mujoco.mj_forward(self.m, self.d)     # derivadas del estado actual (3.1)
                self.pasos += 1
            self.contar_colisiones()
            try:
                self.publicar(tiempo_ros(self.pasos, dt), int(round(self.pasos * dt * 1000)))
            except Exception:
                if rclpy.ok():
                    raise
                return                                 # contexto cerrado con Ctrl+C: salir
            espera = self.pasos * dt / self.factor - (time.monotonic() - inicio)
            if espera > 0:
                time.sleep(espera)

    def publicar(self, stamp, ms: int):
        """Cada mensaje a su frecuencia, según los milisegundos simulados."""
        if ms % 10 == 0:
            self.pub_clock.publish(Clock(clock=stamp))
        if ms % 20 == 0:
            self.odom.actualizar(self.d.qpos[self.qi], self.d.qpos[self.qd], 0.02)
            self.publicar_odom(stamp)
        if ms % 100 == 0:
            self.publicar_scan(stamp)
            self.publicar_real(stamp)
            self.pub_col.publish(UInt32(data=self.colisiones))

    def contar_colisiones(self):
        """Pasos en los que una geom del robot toca algo que no es el suelo."""
        for c in self.d.contact[:self.d.ncon]:
            g1, g2 = c.geom1, c.geom2
            if self.suelo in (g1, g2):
                continue
            if (g1 in self.geoms_robot) != (g2 in self.geoms_robot):
                self.colisiones += 1
                return

    # ------------------------------------------------------------- mensajes
    def publicar_odom(self, stamp):
        o = self.odom
        q = ci.quat_yaw(o.theta)
        msg = Odometry()
        msg.header.stamp, msg.header.frame_id, msg.child_frame_id = stamp, "odom", "base_footprint"
        msg.pose.pose.position.x, msg.pose.pose.position.y = o.x, o.y
        (msg.pose.pose.orientation.w, msg.pose.pose.orientation.x,
         msg.pose.pose.orientation.y, msg.pose.pose.orientation.z) = q
        msg.twist.twist.linear.x, msg.twist.twist.angular.z = o.v, o.w
        self.pub_odom.publish(msg)
        self.tf.sendTransform(transformacion(stamp, "odom", "base_footprint", o.x, o.y, 0, q))

    def publicar_scan(self, stamp):
        rangos = mt.barrido_lidar(self.m, self.d, mt.PREFIJO + "lidar", ANGULOS,
                                  ALCANCE_MIN, ALCANCE_MAX, self.base)
        msg = LaserScan()
        msg.header.stamp, msg.header.frame_id = stamp, "base_scan"
        msg.angle_min, msg.angle_max = float(ANGULOS[0]), float(ANGULOS[-1])
        msg.angle_increment = float(ANGULOS[1] - ANGULOS[0])
        msg.scan_time, msg.time_increment = 0.1, 0.0
        msg.range_min, msg.range_max = ALCANCE_MIN, ALCANCE_MAX
        msg.ranges = rangos.astype(np.float32).tolist()
        self.pub_scan.publish(msg)

    def publicar_real(self, stamp):
        b = self.d.body(self.base)
        msg = PoseStamped()
        msg.header.stamp, msg.header.frame_id = stamp, "map"
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, b.xpos)
        (msg.pose.orientation.w, msg.pose.orientation.x,
         msg.pose.orientation.y, msg.pose.orientation.z) = map(float, b.xquat)
        self.pub_real.publish(msg)

    def destroy_node(self):
        self.fin.set()
        self.hilo.join(timeout=1.0)
        super().destroy_node()


def main():
    rclpy.init()
    nodo = SimuladorTB3()
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            nodo.destroy_node()
            rclpy.try_shutdown()
        except KeyboardInterrupt:      # segundo Ctrl+C (o SIGINT de launch) durante el cierre
            pass


if __name__ == "__main__":
    main()
