"""Ejemplo 1.2 — Cinemática directa: MuJoCo frente a la fórmula analítica.

Para conocer la posición del efector NO hace falta simular dinámica: basta con
fijar las posiciones articulares (``qpos``) y llamar a ``mj_kinematics``, que
calcula la posición y orientación global de cada cuerpo, geom y site:

    datos.qpos[:] = [q1, q2]
    mujoco.mj_kinematics(modelo, datos)
    datos.site_xpos[id_efector]          # posición global del efector

El script compara ese resultado con la fórmula del brazo plano de 2 eslabones
en una rejilla de configuraciones y, con ``--visor``, anima el brazo
moviendo qpos directamente (sin física).

Uso (con el venv activado):
    python cinematica_directa.py              # error máximo en la rejilla
    python cinematica_directa.py --visor      # animación en el visor
"""
import argparse
import math
import sys
import time

import mujoco
import numpy as np

from modelo import cargar_modelo, cinematica_analitica, id_de, longitudes


def posicion_efector(modelo, datos, q1: float, q2: float) -> np.ndarray:
    """(x, y, z) global del site "efector" para la configuración (q1, q2)."""
    datos.qpos[:] = [q1, q2]
    mujoco.mj_kinematics(modelo, datos)       # solo cinemática: rápido, sin dinámica
    return datos.site_xpos[id_de(modelo, mujoco.mjtObj.mjOBJ_SITE, "efector")].copy()


def error_maximo_rejilla(modelo, n: int = 25) -> float:
    """Error máximo (m) entre MuJoCo y la fórmula en una rejilla n×n de q1, q2.

    La rejilla recorre todo el rango de cada joint (``jnt_range``).
    """
    datos = mujoco.MjData(modelo)
    l1, l2 = longitudes(modelo)
    rango_q1, rango_q2 = modelo.jnt_range[0], modelo.jnt_range[1]
    peor = 0.0
    for q1 in np.linspace(*rango_q1, n):
        for q2 in np.linspace(*rango_q2, n):
            xyz = posicion_efector(modelo, datos, q1, q2)
            peor = max(peor, float(np.max(np.abs(xyz[:2] - cinematica_analitica(q1, q2, l1, l2)))))
    return peor


def animar(modelo) -> None:
    """Mueve los joints con senoides en el visor (cinemática pura, sin mj_step)."""
    import mujoco.viewer as visor_mujoco

    datos = mujoco.MjData(modelo)
    with visor_mujoco.launch_passive(modelo, datos) as visor:
        inicio = time.perf_counter()
        while visor.is_running():
            t = time.perf_counter() - inicio
            datos.qpos[:] = [1.2 * math.sin(0.5 * t), 1.5 * math.sin(0.8 * t)]
            mujoco.mj_forward(modelo, datos)  # mj_forward incluye mj_kinematics
            visor.sync()
            time.sleep(1 / 60)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Cinemática directa del brazo de 2 GDL")
    parser.add_argument("--visor", action="store_true", help="animar el brazo en el visor")
    args = parser.parse_args(argv)

    modelo = cargar_modelo()
    l1, l2 = longitudes(modelo)
    print(f"Longitudes leídas del modelo: L1={l1:.3f} m  L2={l2:.3f} m")

    datos = mujoco.MjData(modelo)
    mujoco.mj_resetDataKeyframe(modelo, datos, 0)       # keyframe "home"
    q1, q2 = datos.qpos
    xyz = posicion_efector(modelo, datos, q1, q2)
    print(f"home q=({q1:+.2f}, {q2:+.2f}) rad → efector MuJoCo={np.round(xyz, 4).tolist()}  "
          f"fórmula={np.round(cinematica_analitica(q1, q2, l1, l2), 4).tolist()}")
    print(f"Error máximo en una rejilla 25×25 de todo el rango: {error_maximo_rejilla(modelo):.2e} m")

    if args.visor:
        animar(modelo)
    return 0


if __name__ == "__main__":
    sys.exit(main())
