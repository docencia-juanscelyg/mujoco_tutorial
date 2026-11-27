"""Perfil de mandos de la teleoperación (sin ROS): una lista de fases de velocidad.

Hace las veces de un joystick: cada fase manda una velocidad lineal constante
del TCP (m/s, en el marco panda_link0) durante un tiempo. El perfil por defecto:
  1. adelante, derecha, izquierda: seguimiento de la velocidad pedida;
  2. bajar hacia la mesa más de lo que cabe: Servo debe frenar y pararse antes
     de chocar (comprobación de colisiones con la escena de planificación);
  3. subir: Servo vuelve a obedecer en cuanto el mando se aleja de la mesa.
"""
from dataclasses import dataclass


@dataclass(frozen=True)
class Fase:
    nombre: str
    duracion: float                     # s
    velocidad: tuple[float, float, float]   # m/s (x, y, z)


PERFIL = (
    Fase("adelante", 3.0, (0.06, 0.0, 0.0)),       # de x = 0.31 a x ≈ 0.49: lejos de la base
    Fase("derecha", 2.5, (0.0, -0.06, 0.0)),
    Fase("izquierda", 2.5, (0.0, 0.06, 0.0)),
    Fase("bajar hacia la mesa", 10.0, (0.0, 0.0, -0.06)),
    Fase("subir", 3.0, (0.0, 0.0, 0.06)),
)


def duracion_total(perfil=PERFIL) -> float:
    return sum(f.duracion for f in perfil)


def fase_en(t: float, perfil=PERFIL):
    """(índice, fase) activa en el instante t desde el inicio, o None al terminar."""
    inicio = 0.0
    for i, fase in enumerate(perfil):
        if inicio <= t < inicio + fase.duracion:
            return i, fase
        inicio += fase.duracion
    return None


def velocidad_media(muestras: list[tuple[float, tuple[float, float, float]]]):
    """Velocidad media (x, y, z) entre la primera y la última muestra (t, posición)."""
    (t0, p0), (t1, p1) = muestras[0], muestras[-1]
    dt = t1 - t0
    return tuple((b - a) / dt for a, b in zip(p0, p1))
