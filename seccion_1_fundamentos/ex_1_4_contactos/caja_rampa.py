"""Ejemplo 1.4 — Contacto con fricción: ¿desliza la caja por la rampa?

Física de Coulomb: una caja en una rampa de ángulo θ con coeficiente de
fricción μ
  - se queda quieta si tan θ ≤ μ  (θ ≤ θ_lím = atan μ),
  - desliza con aceleración a = g·(sin θ − μ·cos θ) si tan θ > μ.

El script inclina la rampa a distintos ángulos, suelta la caja, mide cuánto
se desplaza en 1 s y su aceleración media (a = 2·s/t²), y lo compara con la
teoría. Con ``--cono pyramidal --impratio 1`` se ve el "reptado": la caja
avanza milímetros aunque no debería moverse, por la blandura del contacto.

Uso (con el venv activado):
    python caja_rampa.py                               # μ = 0.5, cono elíptico, impratio 10
    python caja_rampa.py --mu 0.3
    python caja_rampa.py --cono pyramidal --impratio 1 # contacto más blando
    python caja_rampa.py --visor --angulo 30           # verla deslizar
"""
import argparse
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

RUTA_MODELO = Path(__file__).resolve().parent / "models" / "rampa.xml"
G = 9.81
SEMIGROSOR_RAMPA = 0.05
SEMILADO_CAJA = 0.05


def rotacion_y(angulo: float) -> tuple[np.ndarray, np.ndarray]:
    """Cuaternión y matriz de rotación de −angulo alrededor de Y.

    Con este signo la rampa SUBE hacia +X: un punto (x, 0, 0) de la rampa
    horizontal pasa a (x·cos θ, 0, x·sin θ). La caja deslizaría hacia −X.
    ``mju_axisAngle2Quat`` y ``mju_quat2Mat`` son utilidades de MuJoCo
    (cuaternión en orden [w, x, y, z]).
    """
    quat = np.zeros(4)
    mujoco.mju_axisAngle2Quat(quat, np.array([0.0, 1.0, 0.0]), -angulo)
    matriz = np.zeros(9)
    mujoco.mju_quat2Mat(matriz, quat)
    return quat, matriz.reshape(3, 3)


def construir(angulo: float, mu: float, cono: str = "elliptic",
              impratio: float = 10.0) -> mujoco.MjModel:
    """Compila el modelo con la rampa inclinada ``angulo`` rad y fricción ``mu``.

    Se modifica el MjSpec (la descripción editable del modelo) y se compila.
    Cambiar ``m.geom_quat`` DESPUÉS de compilar no movería la rampa: es una
    geometría fija cuyo marco coincide con el del mundo (``geom_sameframe``),
    y MuJoCo ignora esos campos para ella (ver README).
    """
    spec = mujoco.MjSpec.from_file(str(RUTA_MODELO))
    quat, rot = rotacion_y(angulo)
    rampa = spec.geom("rampa")
    rampa.quat = quat
    rampa.pos = rot @ [0.0, 0.0, -SEMIGROSOR_RAMPA]     # cara superior por el origen
    rampa.friction[0] = mu
    spec.geom("caja").friction[0] = mu
    spec.option.cone = {"elliptic": mujoco.mjtCone.mjCONE_ELLIPTIC,
                        "pyramidal": mujoco.mjtCone.mjCONE_PYRAMIDAL}[cono]
    spec.option.impratio = impratio
    return spec.compile()


def colocar_caja(modelo: mujoco.MjModel, datos: mujoco.MjData, angulo: float) -> None:
    """Apoya la caja sobre la rampa, girada como ella y en reposo.

    qpos de un freejoint = [x, y, z, qw, qx, qy, qz]. El centro de la caja está
    a medio lado sobre la superficie, en la dirección normal a la rampa.
    """
    quat, rot = rotacion_y(angulo)
    datos.qpos[:3] = rot @ [0.0, 0.0, SEMILADO_CAJA]
    datos.qpos[3:7] = quat
    datos.qvel[:] = 0.0
    mujoco.mj_forward(modelo, datos)


def soltar_caja(angulo: float, mu: float, segundos: float = 1.0, cono: str = "elliptic",
                impratio: float = 10.0) -> tuple[float, float]:
    """Suelta la caja y devuelve (desplazamiento en m, aceleración media en m/s²)."""
    modelo = construir(angulo, mu, cono, impratio)
    datos = mujoco.MjData(modelo)
    colocar_caja(modelo, datos, angulo)
    inicio = datos.qpos[:3].copy()
    for _ in range(int(round(segundos / modelo.opt.timestep))):
        mujoco.mj_step(modelo, datos)
    desplazamiento = float(np.linalg.norm(datos.qpos[:3] - inicio))
    # Movimiento uniformemente acelerado desde el reposo: s = ½·a·t².
    return desplazamiento, 2 * desplazamiento / segundos ** 2


def aceleracion_teorica(angulo: float, mu: float) -> float:
    """g·(sin θ − μ·cos θ) si desliza; 0 si la fricción la sujeta."""
    return max(0.0, G * (math.sin(angulo) - mu * math.cos(angulo)))


def ver(angulo: float, mu: float) -> None:
    """Visor interactivo con la rampa inclinada (Retroceso reinicia en el visor)."""
    import mujoco.viewer as visor_mujoco

    modelo = construir(angulo, mu)
    datos = mujoco.MjData(modelo)
    colocar_caja(modelo, datos, angulo)
    visor_mujoco.launch(modelo, datos)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Caja sobre una rampa con fricción")
    parser.add_argument("--mu", type=float, default=0.5, help="coeficiente de fricción")
    parser.add_argument("--cono", choices=["elliptic", "pyramidal"], default="elliptic")
    parser.add_argument("--impratio", type=float, default=10.0)
    parser.add_argument("--angulos", type=float, nargs="+", default=None,
                        help="grados; por defecto, alrededor del ángulo límite")
    parser.add_argument("--visor", action="store_true")
    parser.add_argument("--angulo", type=float, default=30.0, help="grados (con --visor)")
    args = parser.parse_args(argv)

    if args.visor:
        ver(math.radians(args.angulo), args.mu)
        return 0

    limite = math.degrees(math.atan(args.mu))
    angulos = args.angulos or [10, 20, round(limite - 1, 1), round(limite + 1, 1), 30, 40]
    print(f"μ={args.mu}  ángulo límite atan(μ)={limite:.2f}°  cono={args.cono}  "
          f"impratio={args.impratio}")
    print(f"{'θ (°)':>6} {'desplaz. (mm)':>14} {'a (m/s²)':>9} {'a teoría':>9} {'¿desliza?':>10}")
    for grados in angulos:
        s, a = soltar_caja(math.radians(grados), args.mu, cono=args.cono,
                           impratio=args.impratio)
        a_teo = aceleracion_teorica(math.radians(grados), args.mu)
        print(f"{grados:6.1f} {1000 * s:14.3f} {a:9.4f} {a_teo:9.4f} "
              f"{'sí' if grados > limite else 'no':>10}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
