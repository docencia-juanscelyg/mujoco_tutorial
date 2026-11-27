"""Ejemplo 1.2 — Inspeccionar un modelo MJCF compilado.

MuJoCo convierte el XML en un ``MjModel``: arrays planos de números (uno o
varios valores por cuerpo, joint, geom...). Este script recorre esos arrays
para mostrar QUÉ ha entendido MuJoCo del XML:

  1. Árbol de cuerpos (body_parentid) con sus joints y geoms.
  2. Valores heredados de las clases <default> (damping, armature, rgba...).
  3. Masas e inercias: calculadas desde la geometría (eslabon1) frente a
     indicadas con <inertial> (eslabon2). La del eslabon1 se compara con la
     fórmula analítica de una cápsula.

Uso (con el venv activado):
    python inspeccionar_modelo.py
    python inspeccionar_modelo.py --modelo otro.xml     # cualquier MJCF
"""
import argparse
import sys
from pathlib import Path

import mujoco
import numpy as np

from modelo import RUTA_MODELO, cargar_modelo, id_de, inercia_capsula, masa_capsula

TIPOS_JOINT = {0: "free", 1: "ball", 2: "slide", 3: "hinge"}


def nombre(modelo, tipo, i) -> str:
    """Nombre de un elemento, o "(sin nombre)"."""
    return mujoco.mj_id2name(modelo, tipo, i) or "(sin nombre)"


def arbol(modelo: mujoco.MjModel) -> list[str]:
    """Una línea por cuerpo, sangrada según su profundidad en el árbol.

    body_parentid[i] es el padre del cuerpo i (el mundo, cuerpo 0, es su
    propio padre). Joints y geoms indican a qué cuerpo pertenecen con
    jnt_bodyid y geom_bodyid.
    """
    lineas = []

    def profundidad(i):
        return 0 if i == 0 else 1 + profundidad(modelo.body_parentid[i])

    for b in range(modelo.nbody):
        sangria = "  " * profundidad(b)
        lineas.append(f"{sangria}cuerpo '{nombre(modelo, mujoco.mjtObj.mjOBJ_BODY, b)}'  "
                      f"pos={np.round(modelo.body_pos[b], 3).tolist()}")
        for j in np.nonzero(modelo.jnt_bodyid == b)[0]:
            rango = (f"[{modelo.jnt_range[j][0]:+.2f}, {modelo.jnt_range[j][1]:+.2f}] rad"
                     if modelo.jnt_limited[j] else "sin límite")
            lineas.append(f"{sangria}  joint '{nombre(modelo, mujoco.mjtObj.mjOBJ_JOINT, j)}' "
                          f"{TIPOS_JOINT[modelo.jnt_type[j]]} eje={modelo.jnt_axis[j].tolist()} "
                          f"{rango} damping={modelo.dof_damping[modelo.jnt_dofadr[j]]} "
                          f"armature={modelo.dof_armature[modelo.jnt_dofadr[j]]}")
        for g in np.nonzero(modelo.geom_bodyid == b)[0]:
            tipo = mujoco.mjtGeom(modelo.geom_type[g]).name.removeprefix("mjGEOM_").lower()
            lineas.append(f"{sangria}  geom  '{nombre(modelo, mujoco.mjtObj.mjOBJ_GEOM, g)}' "
                          f"{tipo} size={np.round(modelo.geom_size[g], 3).tolist()} "
                          f"rgba={np.round(modelo.geom_rgba[g].astype(float), 2).tolist()}")
        for s in np.nonzero(modelo.site_bodyid == b)[0]:
            lineas.append(f"{sangria}  site  '{nombre(modelo, mujoco.mjtObj.mjOBJ_SITE, s)}' "
                          f"pos={np.round(modelo.site_pos[s], 3).tolist()}")
    return lineas


def inercias(modelo: mujoco.MjModel) -> list[str]:
    """Masa, centro de masas e inercias principales de cada cuerpo móvil.

    - body_mass: masa (kg).
    - body_ipos: centro de masas en el marco del cuerpo.
    - body_inertia: momentos principales (diagonal en los ejes principales).
    - body_iquat: orientación de esos ejes principales respecto al cuerpo.
    """
    lineas = []
    for b in range(1, modelo.nbody):
        lineas.append(f"'{nombre(modelo, mujoco.mjtObj.mjOBJ_BODY, b)}': "
                      f"masa={modelo.body_mass[b]:.4f} kg  "
                      f"cdm={np.round(modelo.body_ipos[b], 4).tolist()}  "
                      f"I_principales={np.round(modelo.body_inertia[b], 6).tolist()}  "
                      f"iquat={np.round(modelo.body_iquat[b], 3).tolist()}")
    return lineas


def comprobar_capsula(modelo: mujoco.MjModel) -> list[str]:
    """Compara masa e inercia del eslabon1 con la fórmula de la cápsula."""
    b = id_de(modelo, mujoco.mjtObj.mjOBJ_BODY, "eslabon1")
    g = id_de(modelo, mujoco.mjtObj.mjOBJ_GEOM, "eslabon1")
    radio, media_longitud = modelo.geom_size[g][0], modelo.geom_size[g][1]
    densidad = 1000.0                             # la de la clase "brazo" en el XML
    m_teo = masa_capsula(radio, 2 * media_longitud, densidad)
    i_eje, i_perp = inercia_capsula(radio, 2 * media_longitud, densidad)
    # MuJoCo ordena los momentos principales: para una cápsula, dos iguales
    # (perpendiculares) y uno pequeño (el eje). Ordenamos ambos para comparar.
    sim = np.sort(modelo.body_inertia[b])
    teo = np.sort([i_eje, i_perp, i_perp])
    return [f"masa      MuJoCo={modelo.body_mass[b]:.6f}  fórmula={m_teo:.6f}  "
            f"error={abs(modelo.body_mass[b] - m_teo):.1e}",
            f"inercias  MuJoCo={np.round(sim, 7).tolist()}  fórmula={np.round(teo, 7).tolist()}  "
            f"error máx={np.max(np.abs(sim - teo)):.1e}"]


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Inspecciona un modelo MJCF compilado")
    parser.add_argument("--modelo", type=Path, default=RUTA_MODELO)
    args = parser.parse_args(argv)

    modelo = cargar_modelo(args.modelo)
    print(f"Modelo '{args.modelo.name}': nbody={modelo.nbody} njnt={modelo.njnt} "
          f"ngeom={modelo.ngeom} nsite={modelo.nsite} nq={modelo.nq} nv={modelo.nv} "
          f"nkey={modelo.nkey}")
    print("\n== Árbol de cuerpos ==")
    print("\n".join(arbol(modelo)))
    print("\n== Masas e inercias ==")
    print("\n".join(inercias(modelo)))
    if args.modelo == RUTA_MODELO:
        print("\n== eslabon1: MuJoCo frente a la fórmula de la cápsula ==")
        print("\n".join(comprobar_capsula(modelo)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
