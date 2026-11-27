"""Nodo que verifica ``/joint_states`` de una simulación en marcha.

Escucha ``/joint_states`` durante ``--duracion`` segundos y comprueba:
  - que llegan mensajes;
  - que contienen ``joint1`` y ``joint2``;
  - que la frecuencia de publicación está en [45, 55] Hz. El
    ``joint_state_broadcaster`` de las demos está configurado a 50 Hz.

La frecuencia se calcula con ``header.stamp``, que es **tiempo de simulación**
(las demos usan ``/clock`` y ``use_sim_time``). Así la medida no depende de lo
cargado que esté el ordenador.

Uso (con ``pid_headless.launch.py`` o ``robot_basico.launch.py`` en marcha):
    ros2 run ex_0_2_paquetes_apt verificar_joint_states --duracion 3

Imprime una línea y termina con código 0 (OK) o 1 (FALLO):
    OK frecuencia=50.0 Hz articulaciones=['joint1', 'joint2']
    FALLO faltan articulaciones: joint2
"""
import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from ex_0_2_paquetes_apt.utilidades import frecuencia_media, stamp_a_segundos

FREC_MIN, FREC_MAX = 45.0, 55.0
REQUERIDAS = ("joint1", "joint2")


class Verificador(Node):
    """Acumula las marcas de tiempo y los nombres de articulación recibidos."""

    def __init__(self):
        super().__init__("verificar_joint_states")
        self.tiempos: list[float] = []
        self.nombres: set[str] = set()
        # Cola de 50: a 50 Hz cabe 1 s de mensajes aunque el spin se retrase.
        self.create_subscription(JointState, "/joint_states", self._al_recibir, 50)

    def _al_recibir(self, msg: JointState):
        self.tiempos.append(stamp_a_segundos(msg.header.stamp))
        self.nombres.update(msg.name)


def evaluar(tiempos: list[float], nombres: set[str]) -> tuple[bool, str]:
    """Aplica los criterios y devuelve ``(ok, línea a imprimir)``.

    Es una función pura (sin ROS) para poder probarla con datos sintéticos.
    """
    if not tiempos:
        return False, "FALLO no llega /joint_states"
    f = frecuencia_media(tiempos)
    faltan = [j for j in REQUERIDAS if j not in nombres]
    if faltan:
        return False, f"FALLO faltan articulaciones: {', '.join(faltan)}"
    if not FREC_MIN <= f <= FREC_MAX:
        return False, f"FALLO frecuencia={f:.1f} Hz fuera de [{FREC_MIN}, {FREC_MAX}]"
    return True, f"OK frecuencia={f:.1f} Hz articulaciones={sorted(nombres)}"


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Verifica /joint_states")
    parser.add_argument("--duracion", type=float, default=3.0,
                        help="segundos de escucha (reloj de pared)")
    args = parser.parse_args(rclpy.utilities.remove_ros_args(argv or sys.argv)[1:])

    rclpy.init()
    nodo = Verificador()
    t0 = time.monotonic()
    while time.monotonic() - t0 < args.duracion:
        rclpy.spin_once(nodo, timeout_sec=0.05)
    ok, linea = evaluar(nodo.tiempos, nodo.nombres)
    print(linea, flush=True)        # flush: que salga aunque stdout sea una tubería
    nodo.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
