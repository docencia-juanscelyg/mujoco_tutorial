"""Funciones puras (sin ROS) que usan los nodos y los tests del ejemplo.

Mantenerlas fuera de los nodos permite probarlas con pytest sin arrancar ROS
ni el simulador (ver ``test/test_unit_utilidades.py``).
"""
from collections.abc import Sequence


def frecuencia_media(tiempos: Sequence[float]) -> float:
    """Frecuencia media en Hz a partir de marcas de tiempo crecientes (s).

    Con N muestras hay N-1 intervalos entre la primera y la última:
        f = (N - 1) / (t_N - t_1)
    Devuelve 0.0 si hay menos de dos muestras o el intervalo es nulo.
    """
    if len(tiempos) < 2 or tiempos[-1] <= tiempos[0]:
        return 0.0
    return (len(tiempos) - 1) / (tiempos[-1] - tiempos[0])


def stamp_a_segundos(stamp) -> float:
    """Convierte un ``builtin_interfaces/msg/Time`` (sec + nanosec) a segundos."""
    return stamp.sec + stamp.nanosec * 1e-9


def error_maximo(nombres: Sequence[str], posiciones: Sequence[float],
                 objetivo: dict[str, float]) -> float:
    """Máximo de ``|posición − objetivo|`` para las articulaciones de ``objetivo``.

    ``nombres`` y ``posiciones`` son los campos ``name`` y ``position`` de un
    ``sensor_msgs/msg/JointState``: van emparejados por índice, pero el orden
    no está garantizado, así que se emparejan por nombre con ``zip``.
    Lanza ``KeyError`` si falta alguna articulación en ``nombres``.
    """
    actual = dict(zip(nombres, posiciones))
    return max(abs(actual[j] - q) for j, q in objetivo.items())
