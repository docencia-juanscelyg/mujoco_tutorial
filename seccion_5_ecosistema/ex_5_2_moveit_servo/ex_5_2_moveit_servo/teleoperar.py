"""Ejemplo 5.2 — Teleoperación cartesiana con MoveIt Servo.

1. Añade la mesa a la escena de planificación de Servo (topic /collision_object).
2. Pone Servo en modo TWIST (servicio /servo_node/switch_command_type).
3. Publica a 100 Hz un geometry_msgs/TwistStamped en /servo_node/delta_twist_cmds
   siguiendo perfil.PERFIL (como haría un joystick).
4. Mide la posición del TCP con TF (panda_link0 → panda_hand) y escucha
   /servo_node/status. Por cada fase informa de la velocidad medida y de los
   estados de Servo; en la de bajar, de la altura mínima del TCP sobre la mesa.

Sale con 0 si el TCP siguió la velocidad en el plano (±20 %), no bajó del
tablero y Servo avisó de la colisión inminente (DECELERATE/HALT_FOR_COLLISION).

Uso (con servo.launch.py en marcha):
    ros2 run ex_5_2_moveit_servo teleoperar --ros-args -p use_sim_time:=true
"""
import sys
import time

import rclpy
from geometry_msgs.msg import Pose, TwistStamped
from moveit_msgs.msg import CollisionObject, ServoStatus
from moveit_msgs.srv import ServoCommandType
from rclpy.node import Node
from rclpy.time import Time
from shape_msgs.msg import SolidPrimitive
from tf2_ros import Buffer, TransformListener

from ex_5_2_moveit_servo.perfil import PERFIL, fase_en, velocidad_media

TCP_DESDE_MANO = 0.1034                       # m (como en el ejemplo 5.1)
MESA = (0.5, 0.0, 0.1, 0.5, 0.8, 0.2)         # centro y lados: generar_escena_panda.py (5.1)
TABLERO = MESA[2] + MESA[5] / 2               # z = 0.2
COLISION = {ServoStatus.DECELERATE_FOR_COLLISION, ServoStatus.HALT_FOR_COLLISION}


def mesa() -> CollisionObject:
    obj = CollisionObject()
    obj.id, obj.header.frame_id = "mesa", "panda_link0"
    forma = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(MESA[3:]))
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = MESA[:3]
    pose.orientation.w = 1.0
    obj.primitives, obj.primitive_poses = [forma], [pose]
    obj.operation = CollisionObject.ADD
    return obj


class Teleoperar(Node):

    def __init__(self):
        super().__init__("teleoperar")
        self.pub_twist = self.create_publisher(TwistStamped, "/servo_node/delta_twist_cmds", 10)
        self.pub_obj = self.create_publisher(CollisionObject, "/collision_object", 10)
        self.cli_modo = self.create_client(ServoCommandType, "/servo_node/switch_command_type")
        self.estados = []                              # (t, código)
        self.create_subscription(ServoStatus, "/servo_node/status",
                                 lambda m: self.estados.append((time.monotonic(), m.code)), 10)
        self.tf = Buffer()
        self.escucha = TransformListener(self.tf, self)

    def tcp(self):
        """(tiempo simulado, posición del TCP en panda_link0), o None si aún no hay TF.

        Se usa el sello del TF (tiempo SIMULADO): Servo trabaja con use_sim_time y
        las velocidades que pide son por segundo simulado. Si la simulación va más
        lenta que el reloj de pared, medir con time.monotonic() daría velocidades
        menores que las pedidas.
        """
        try:
            t = self.tf.lookup_transform("panda_link0", "panda_hand", Time())
        except Exception:
            return None
        p = t.transform.translation
        sello = t.header.stamp.sec + t.header.stamp.nanosec * 1e-9
        return sello, (p.x, p.y, p.z - TCP_DESDE_MANO)  # la mano apunta hacia abajo

    def ejecutar(self) -> int:
        log = self.get_logger()
        # --- Preparación ---------------------------------------------------------
        if not self.cli_modo.wait_for_service(timeout_sec=60.0):
            log.error("No está /servo_node/switch_command_type")
            return 2
        while self.tcp() is None:
            rclpy.spin_once(self, timeout_sec=0.1)
        for _ in range(10):                            # la mesa, varias veces por si tarda
            self.pub_obj.publish(mesa())
            rclpy.spin_once(self, timeout_sec=0.1)
        futuro = self.cli_modo.call_async(ServoCommandType.Request(command_type=ServoCommandType.Request.TWIST))
        rclpy.spin_until_future_complete(self, futuro, timeout_sec=5.0)
        if not futuro.result() or not futuro.result().success:
            log.error("Servo no acepta el modo TWIST")
            return 2
        log.info(f"TCP inicial {tuple(round(v, 3) for v in self.tcp()[1])}; tablero a z = {TABLERO}")

        # --- Bucle de mandos a 100 Hz -------------------------------------------
        trayectorias = {i: [] for i in range(len(PERFIL))}
        estados = {i: set() for i in range(len(PERFIL))}
        t0 = time.monotonic()
        while rclpy.ok():
            t = time.monotonic() - t0
            activa = fase_en(t)
            if activa is None:
                break
            i, fase = activa
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "panda_link0"
            msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z = fase.velocidad
            self.pub_twist.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.0)
            muestra = self.tcp()
            if muestra is not None and (not trayectorias[i] or muestra[0] > trayectorias[i][-1][0]):
                trayectorias[i].append(muestra)
            while self.estados:
                estados[i].add(self.estados.pop(0)[1])
            time.sleep(0.01)

        # --- Informe -------------------------------------------------------------
        ok = True
        for i, fase in enumerate(PERFIL):
            tr = trayectorias[i]
            nombres = sorted(estados[i])
            if fase.velocidad[2] == 0:
                # Seguimiento en el plano, en régimen: último segundo de la fase. Al
                # principio el filtro de aceleración de Servo aún está cambiando de sentido.
                estable = [m for m in tr if tr[-1][0] - m[0] <= 1.0]
                eje = 0 if fase.velocidad[0] != 0 else 1
                v = velocidad_media(estable)[eje]
                error = abs(v - fase.velocidad[eje]) / abs(fase.velocidad[eje])
                ok &= error < 0.2
                log.info(f"{fase.nombre:20s} v{'xy'[eje]} pedida {fase.velocidad[eje]:+.3f}  "
                         f"medida {v:+.3f} m/s (error {error * 100:.1f} %)  estados {nombres}")
            elif fase.velocidad[2] < 0:
                z_min = min(m[1][2] for m in tr)
                ok &= z_min > TABLERO and bool(estados[i] & COLISION)
                log.info(f"{fase.nombre:20s} TCP mínimo z = {z_min:.3f} m "
                         f"({(z_min - TABLERO) * 1000:.1f} mm sobre el tablero)  estados {nombres}")
            else:
                # Sin criterio: Servo escala la velocidad por la proximidad a la mesa SIN
                # mirar la dirección del mando, así que pegado a ella también sube muy despacio.
                dz = tr[-1][1][2] - tr[0][1][2]
                log.info(f"{fase.nombre:20s} sube {dz * 1000:.1f} mm de {fase.velocidad[2] * fase.duracion * 1000:.0f} "
                         f"pedidos  estados {nombres}")
        log.info("Códigos: 0 sin avisos, 4 frenando por colisión, 5 parada por colisión")
        return 0 if ok else 1


def main():
    rclpy.init()
    nodo = Teleoperar()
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
