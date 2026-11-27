"""Ejemplo 3.3 — Nodo que localiza el cubo rojo con la cámara (consumidor).

Mismo algoritmo que el ejemplo 2.5, pero ahora con mensajes de ROS:
  - imagen RGB y de profundidad (sensor_msgs/Image) y CameraInfo (matriz K);
  - la pose de la cámara se obtiene de TF (mundo → camara_optica), no del simulador;
  - publica la estimación como geometry_msgs/PointStamped en /cubo/estimado.

No sabe nada de MuJoCo: funcionaría igual con una cámara RGB-D real.

Uso:
    ros2 run ex_3_3_sensores_ros detector_cubo --ros-args -p use_sim_time:=true
"""
import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener

from ex_3_3_sensores_ros.geometria import retroproyectar_optico, segmentar_rojo

MEDIO_LADO = 0.025


def cuaternion_a_matriz(w, x, y, z) -> np.ndarray:
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


class DetectorCubo(Node):

    def __init__(self):
        super().__init__("detector_cubo")
        self.info = None
        # RGB y profundidad llegan por topics distintos y en cualquier orden: se
        # guardan por sello de tiempo y se procesan cuando están las dos.
        self.pendientes: dict[tuple[int, int], dict] = {}
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(CameraInfo, "camara/camera_info", self.al_recibir_info, 5)
        self.create_subscription(Image, "camara/depth", self.al_recibir_imagen, 5)
        self.create_subscription(Image, "camara/image_raw", self.al_recibir_imagen, 5)
        self.pub = self.create_publisher(PointStamped, "cubo/estimado", 10)

    def al_recibir_info(self, msg: CameraInfo):
        self.info = msg

    def al_recibir_imagen(self, msg: Image):
        clave = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        par = self.pendientes.setdefault(clave, {})
        par[msg.encoding] = msg
        if "rgb8" in par and "32FC1" in par:
            del self.pendientes[clave]
            self.procesar(par["rgb8"], par["32FC1"])
        # No acumular pares incompletos viejos.
        for vieja in sorted(self.pendientes)[:-4]:
            del self.pendientes[vieja]

    def procesar(self, msg: Image, msg_profundidad: Image):
        if self.info is None:
            return
        rgb = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        # 32FC1: un float32 por píxel, en metros.
        profundidad = np.frombuffer(msg_profundidad.data, np.float32).reshape(msg.height, msg.width)
        mascara = segmentar_rojo(rgb)
        if not mascara.any():
            return
        v, u = np.nonzero(mascara)
        fx, cx, fy, cy = self.info.k[0], self.info.k[2], self.info.k[4], self.info.k[5]
        puntos = retroproyectar_optico(u, v, profundidad[v, u], fx, fy, cx, cy)
        try:
            t = self.buffer.lookup_transform("mundo", msg.header.frame_id, Time())
        except TransformException:
            return
        r = t.transform.rotation
        rot = cuaternion_a_matriz(r.w, r.x, r.y, r.z)
        tr = t.transform.translation
        centro = (puntos @ rot.T).mean(axis=0) + np.array([tr.x, tr.y, tr.z])
        centro[2] -= MEDIO_LADO                       # cara superior → centro del cubo
        salida = PointStamped()
        salida.header.stamp, salida.header.frame_id = msg.header.stamp, "mundo"
        salida.point.x, salida.point.y, salida.point.z = map(float, centro)
        self.pub.publish(salida)


def main():
    rclpy.init()
    nodo = DetectorCubo()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
