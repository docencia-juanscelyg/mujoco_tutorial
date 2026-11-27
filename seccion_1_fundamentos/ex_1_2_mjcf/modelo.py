"""Carga del modelo del ejemplo 1.2 y fórmulas de referencia.

Lo comparten ``inspeccionar_modelo.py``, ``cinematica_directa.py`` y los tests.
"""
import math
from pathlib import Path

import mujoco
import numpy as np

RUTA_MODELO = Path(__file__).resolve().parent / "models" / "brazo_2gdl.xml"


def cargar_modelo(ruta: Path = RUTA_MODELO) -> mujoco.MjModel:
    return mujoco.MjModel.from_xml_path(str(ruta))


def id_de(modelo: mujoco.MjModel, tipo: mujoco.mjtObj, nombre: str) -> int:
    """Índice de un elemento por su nombre. Lanza KeyError si no existe.

    ``mj_name2id`` devuelve -1 si no lo encuentra; aquí lo convertimos en un
    error explícito para no indexar arrays con -1 por accidente.
    """
    i = mujoco.mj_name2id(modelo, tipo, nombre)
    if i < 0:
        raise KeyError(f"no existe {tipo.name} '{nombre}'")
    return i


def masa_capsula(radio: float, longitud: float, densidad: float) -> float:
    """Cilindro (π·r²·h) + dos semiesferas (4/3·π·r³), por la densidad."""
    return densidad * (math.pi * radio ** 2 * longitud + 4 / 3 * math.pi * radio ** 3)


def inercia_capsula(radio: float, longitud: float, densidad: float) -> tuple[float, float]:
    """Momentos de inercia de una cápsula respecto a su centro de masas.

    Devuelve (I_eje, I_perpendicular): alrededor de su eje longitudinal y
    alrededor de un eje perpendicular que pasa por el centro.

    Se suman cilindro y dos semiesferas. Cada semiesfera tiene su centro de
    masas a 3r/8 de su cara plana; el teorema de Steiner la traslada al centro
    de la cápsula, a una distancia h/2 + 3r/8.
    """
    r, h = radio, longitud
    m_cil = densidad * math.pi * r ** 2 * h
    m_semi = densidad * 2 / 3 * math.pi * r ** 3
    i_eje = m_cil * r ** 2 / 2 + 2 * m_semi * 2 * r ** 2 / 5
    i_perp = (m_cil * (r ** 2 / 4 + h ** 2 / 12)
              + 2 * m_semi * (2 * r ** 2 / 5 + h ** 2 / 4 + 3 * h * r / 8))
    return i_eje, i_perp


def longitudes(modelo: mujoco.MjModel) -> tuple[float, float]:
    """(L1, L2) leídas del modelo, no escritas a mano.

    L1 = posición del cuerpo "eslabon2" en su padre (dónde está el codo).
    L2 = posición del site "efector" en "eslabon2".
    """
    codo = id_de(modelo, mujoco.mjtObj.mjOBJ_BODY, "eslabon2")
    efector = id_de(modelo, mujoco.mjtObj.mjOBJ_SITE, "efector")
    return float(np.linalg.norm(modelo.body_pos[codo])), float(np.linalg.norm(modelo.site_pos[efector]))


def cinematica_analitica(q1: float, q2: float, l1: float, l2: float) -> np.ndarray:
    """Posición (x, y) del efector de un brazo plano de 2 eslabones.

        x = L1·cos(q1) + L2·cos(q1 + q2)
        y = L1·sin(q1) + L2·sin(q1 + q2)
    """
    return np.array([l1 * math.cos(q1) + l2 * math.cos(q1 + q2),
                     l1 * math.sin(q1) + l2 * math.sin(q1 + q2)])
