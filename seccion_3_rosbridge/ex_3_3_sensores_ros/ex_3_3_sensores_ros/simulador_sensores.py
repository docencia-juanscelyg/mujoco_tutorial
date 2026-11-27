"""Ejemplo 3.3 — Nodo que simula la escena y publica sus sensores en ROS 2.

Un hilo avanza la física en tiempo real (paso de 2 ms) y publica:

    /clock                       cada 10 ms simulados
    /imu        sensor_msgs/Imu          100 Hz   (gyro, accel y orientación de MuJoCo)
    /scan       sensor_msgs/LaserScan     10 Hz   (181 rayos con mj_ray)
    /camara/image_raw   Image rgb8         5 Hz   (mujoco.Renderer, EGL)
    /camara/depth       Image 32FC1        5 Hz   (profundidad en metros)
    /camara/camera_info CameraInfo         5 Hz   (matriz K del pinhole)
    /cubo/pose  geometry_msgs/PoseStamped 10 Hz   (verdad del simulador, para evaluar)
    TF: mundo → camara_optica, lidar (estáticos); mundo → imu (gira)

Uso:
    ros2 run ex_3_3_sensores_ros simulador_sensores --ros-args -p semilla:=3
"""
import os

os.environ.setdefault("MUJOCO_GL", "egl")      # antes de importar mujoco

import math  # noqa: E402
import threading  # noqa: E402
import time  # noqa: E402

import mujoco  # noqa: E402
import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from ament_index_python.packages import get_package_share_directory  # noqa: E402
from geometry_msgs.msg import PoseStamped, TransformStamped  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan  # noqa: E402
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster  # noqa: E402

from ex_3_3_sensores_ros.geometria import (  # noqa: E402
    barrido_laser, intrinsecos, matriz_k, pose_optica)

ANCHO, ALTO = 640, 480
ANGULOS = np.radians(np.arange(-90, 91, 1.0))      # 181 rayos, 1° de resolución
ALCANCE = 3.0


def tiempo_ros(pasos: int, dt: float):
    """Tiempo de simulación como builtin_interfaces/Time, desde pasos enteros."""
    ns = int(round(pasos * dt * 1e9))
    from builtin_interfaces.msg import Time
    return Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)


def transformacion(stamp, padre, hijo, pos, quat) -> TransformStamped:
    t = TransformStamped()
    t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, padre, hijo
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = map(float, pos)
    (t.transform.rotation.w, t.transform.rotation.x,
     t.transform.rotation.y, t.transform.rotation.z) = map(float, quat)
    return t


class SimuladorSensores(Node):

    def __init__(self):
        super().__init__("simulador_sensores")
        ruta = os.path.join(get_package_share_directory("ex_3_3_sensores_ros"), "models",
                            "mesa_sensores.xml")
        self.semilla = self.declare_parameter("semilla", 0).value
        self.omega = self.declare_parameter("velocidad_plataforma", 0.5).value   # rad/s
        self.m = mujoco.MjModel.from_xml_path(ruta)
        self.d = mujoco.MjData(self.m)
        self.colocar_cubo()
        self.d.ctrl[0] = self.omega
        self.pasos = 0

        self.pub_clock = self.create_publisher(Clock, "/clock", 10)
        self.pub_imu = self.create_publisher(Imu, "imu", qos_profile_sensor_data)
        self.pub_scan = self.create_publisher(LaserScan, "scan", qos_profile_sensor_data)
        self.pub_rgb = self.create_publisher(Image, "camara/image_raw", 5)
        self.pub_depth = self.create_publisher(Image, "camara/depth", 5)
        self.pub_info = self.create_publisher(CameraInfo, "camara/camera_info", 5)
        self.pub_cubo = self.create_publisher(PoseStamped, "cubo/pose", 10)
        self.tf = TransformBroadcaster(self)
        self.tf_estatico = StaticTransformBroadcaster(self)
        self.f, self.cx, self.cy = intrinsecos(self.m.cam("cenital").fovy[0], ANCHO, ALTO)

        mujoco.mj_forward(self.m, self.d)
        self.publicar_tf_estaticos()
        self.fin = threading.Event()
        self.hilo = threading.Thread(target=self.bucle, daemon=True)
        self.hilo.start()

    def colocar_cubo(self):
        """Posición aleatoria del cubo en la mesa (como colocar_cubo del 2.5)."""
        rng = np.random.default_rng(self.semilla)
        j = self.m.joint(0).qposadr[0]                 # el freejoint del cubo es la joint 0
        self.d.qpos[j:j + 3] = [rng.uniform(-0.1, 0.4), rng.uniform(-0.05, 0.28), 0.775]

    def publicar_tf_estaticos(self):
        # Cámara: marco ÓPTICO de ROS (z hacia delante, y hacia abajo).
        cam = self.d.cam("cenital")
        pos, quat = pose_optica(cam.xpos, cam.xmat)
        lidar = self.d.site("lidar")
        q_lidar = np.zeros(4)
        mujoco.mju_mat2Quat(q_lidar, lidar.xmat)
        stamp = tiempo_ros(0, self.m.opt.timestep)
        self.tf_estatico.sendTransform([
            transformacion(stamp, "mundo", "camara_optica", pos, quat),
            transformacion(stamp, "mundo", "lidar", lidar.xpos, q_lidar)])

    # ------------------------------------------------------------------ bucle
    def bucle(self):
        dt = self.m.opt.timestep
        renderer = mujoco.Renderer(self.m, ALTO, ANCHO)    # el contexto GL vive en este hilo
        inicio = time.monotonic()
        while not self.fin.is_set() and rclpy.ok():
            mujoco.mj_step(self.m, self.d)
            mujoco.mj_forward(self.m, self.d)   # derivadas del estado actual (ver ejemplo 3.1)
            self.pasos += 1
            stamp = tiempo_ros(self.pasos, dt)
            ms = int(round(self.pasos * dt * 1000))
            if ms % 10 == 0:
                self.pub_clock.publish(Clock(clock=stamp))
                self.publicar_imu(stamp)
            if ms % 100 == 0:
                self.publicar_scan(stamp)
                self.publicar_cubo(stamp)
            if ms % 200 == 0:
                self.publicar_camara(renderer, stamp)
            espera = self.pasos * dt - (time.monotonic() - inicio)
            if espera > 0:
                time.sleep(espera)
        renderer.close()

    # ------------------------------------------------------------- mensajes
    def publicar_imu(self, stamp):
        gyro, accel, quat = (self.d.sensor(n).data for n in ("imu_gyro", "imu_accel", "imu_quat"))
        msg = Imu()
        msg.header.stamp, msg.header.frame_id = stamp, "imu"
        msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z = map(float, quat)
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = map(float, gyro)
        (msg.linear_acceleration.x, msg.linear_acceleration.y,
         msg.linear_acceleration.z) = map(float, accel)
        self.pub_imu.publish(msg)
        site = self.d.site("imu")
        self.tf.sendTransform(transformacion(stamp, "mundo", "imu", site.xpos, quat))

    def publicar_scan(self, stamp):
        msg = LaserScan()
        msg.header.stamp, msg.header.frame_id = stamp, "lidar"
        msg.angle_min, msg.angle_max = float(ANGULOS[0]), float(ANGULOS[-1])
        msg.angle_increment = float(ANGULOS[1] - ANGULOS[0])
        msg.range_min, msg.range_max = 0.02, ALCANCE
        msg.ranges = barrido_laser(self.m, self.d, "lidar", ANGULOS, ALCANCE).astype(float).tolist()
        self.pub_scan.publish(msg)

    def publicar_cubo(self, stamp):
        msg = PoseStamped()
        msg.header.stamp, msg.header.frame_id = stamp, "mundo"
        p = self.d.body("cubo_rojo").xpos
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, p)
        msg.pose.orientation.w = 1.0
        self.pub_cubo.publish(msg)

    def publicar_camara(self, renderer, stamp):
        renderer.update_scene(self.d, camera="cenital")
        rgb = renderer.render()
        renderer.enable_depth_rendering()
        renderer.update_scene(self.d, camera="cenital")
        profundidad = renderer.render().astype(np.float32)
        renderer.disable_depth_rendering()
        # Image a mano (sin cv_bridge): alto, ancho, codificación, bytes por fila y datos.
        for pub, datos, codificacion, bytes_px in ((self.pub_rgb, rgb, "rgb8", 3),
                                                    (self.pub_depth, profundidad, "32FC1", 4)):
            msg = Image(height=ALTO, width=ANCHO, encoding=codificacion, is_bigendian=0,
                        step=ANCHO * bytes_px, data=datos.tobytes())
            msg.header.stamp, msg.header.frame_id = stamp, "camara_optica"
            pub.publish(msg)
        info = CameraInfo(height=ALTO, width=ANCHO, distortion_model="plumb_bob",
                          d=[0.0] * 5, k=matriz_k(self.f, self.cx, self.cy),
                          r=[1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0],
                          p=[self.f, 0.0, self.cx, 0.0, 0.0, self.f, self.cy, 0.0, 0.0, 0.0, 1.0, 0.0])
        info.header.stamp, info.header.frame_id = stamp, "camara_optica"
        self.pub_info.publish(info)

    def destroy_node(self):
        self.fin.set()
        self.hilo.join(timeout=2)
        super().destroy_node()


def main():
    rclpy.init()
    nodo = SimuladorSensores()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
