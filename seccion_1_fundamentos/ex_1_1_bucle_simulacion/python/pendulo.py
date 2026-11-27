"""Ejemplo 1.1 (Python) — Periodo de un péndulo: simulación frente a teoría.

El bucle básico de MuJoCo es siempre el mismo:

    modelo = mujoco.MjModel.from_xml_path(...)   # 1. cargar (constante)
    datos  = mujoco.MjData(modelo)               # 2. estado (cambia)
    while ...:
        mujoco.mj_step(modelo, datos)            # 3. avanzar un paso

Este script lo usa para medir el periodo de oscilación del péndulo de
``../models/pendulo.xml`` y compararlo con dos predicciones teóricas:

  - **ángulos pequeños**: T₀ = 2π·√(I / (m·g·d)). No depende de la amplitud;
  - **exacta**: T = T₀ · 2·K(k)/π con k = sin(θ₀/2), donde K es la integral
    elíptica completa de primera especie. Crece con la amplitud θ₀.

I (inercia respecto a la bisagra), m (masa) y d (distancia del centro de masas
a la bisagra) se leen del propio modelo de MuJoCo.

Uso (con el venv activado):
    python pendulo.py                     # amplitudes 5°, 30°, 90° y 150°
    python pendulo.py --theta0 45 120     # amplitudes a elegir (grados)
"""
import argparse
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

# El modelo está en la carpeta models/ del ejemplo, compartida con la parte C++.
RUTA_MODELO = Path(__file__).resolve().parents[1] / "models" / "pendulo.xml"


def cargar_modelo(ruta: Path = RUTA_MODELO) -> mujoco.MjModel:
    """Compila el MJCF en un MjModel."""
    return mujoco.MjModel.from_xml_path(str(ruta))


# ---------------------------------------------------------------------------
# Teoría
# ---------------------------------------------------------------------------

def parametros_fisicos(modelo: mujoco.MjModel) -> tuple[float, float, float, float]:
    """Devuelve (I, m, d, g) del péndulo, leídos de MuJoCo.

    - I: inercia articular. Es la matriz de masas M(q) del sistema; con un
      solo grado de libertad es 1×1. ``mj_fullM`` la convierte del formato
      disperso interno (``datos.M``) a una matriz densa.
    - m: masa total del cuerpo ("pendulo").
    - d: distancia del centro de masas (``body_ipos``) al origen del cuerpo,
      donde está la bisagra.
    - g: módulo de la gravedad (``opt.gravity``).
    """
    datos = mujoco.MjData(modelo)
    mujoco.mj_forward(modelo, datos)          # calcula M(q) sin avanzar el tiempo
    matriz_masas = np.zeros((modelo.nv, modelo.nv))
    mujoco.mj_fullM(modelo, datos, matriz_masas)
    cuerpo = mujoco.mj_name2id(modelo, mujoco.mjtObj.mjOBJ_BODY, "pendulo")
    inercia = matriz_masas[0, 0]
    masa = modelo.body_mass[cuerpo]
    distancia = float(np.linalg.norm(modelo.body_ipos[cuerpo]))
    gravedad = float(np.linalg.norm(modelo.opt.gravity))
    return inercia, masa, distancia, gravedad


def periodo_angulos_pequenos(modelo: mujoco.MjModel) -> float:
    """T₀ = 2π·√(I / (m·g·d)): válido solo para amplitudes pequeñas."""
    inercia, masa, distancia, gravedad = parametros_fisicos(modelo)
    return 2 * math.pi * math.sqrt(inercia / (masa * gravedad * distancia))


def integral_eliptica_k(k: float) -> float:
    """Integral elíptica completa de primera especie K(k), con 0 ≤ k < 1.

    Se calcula con la media aritmético-geométrica (AGM), que converge en
    pocas iteraciones: K(k) = π / (2·AGM(1, √(1 − k²))).
    """
    a, b = 1.0, math.sqrt(1.0 - k * k)
    while abs(a - b) > 1e-15:
        a, b = (a + b) / 2, math.sqrt(a * b)
    return math.pi / (2 * a)


def periodo_exacto(modelo: mujoco.MjModel, theta0: float) -> float:
    """Periodo para una amplitud θ₀ (rad), sin la aproximación de ángulo pequeño."""
    k = math.sin(theta0 / 2)
    return periodo_angulos_pequenos(modelo) * 2 * integral_eliptica_k(k) / math.pi


# ---------------------------------------------------------------------------
# Simulación y medida
# ---------------------------------------------------------------------------

def simular(modelo: mujoco.MjModel, theta0: float,
            duracion: float) -> tuple[np.ndarray, np.ndarray]:
    """Suelta el péndulo desde θ₀ (rad) en reposo y registra θ(t).

    Devuelve dos arrays: tiempos y ángulos, uno por paso de simulación.
    """
    datos = mujoco.MjData(modelo)
    datos.qpos[0] = theta0                     # condición inicial: ángulo...
    datos.qvel[0] = 0.0                        # ...y velocidad nula
    pasos = int(round(duracion / modelo.opt.timestep))
    tiempos = np.empty(pasos)
    angulos = np.empty(pasos)
    for i in range(pasos):
        mujoco.mj_step(modelo, datos)
        tiempos[i] = datos.time
        angulos[i] = datos.qpos[0]
    return tiempos, angulos


def cruces_ascendentes(tiempos: np.ndarray, x: np.ndarray) -> np.ndarray:
    """Instantes en que x pasa de negativo a positivo.

    Entre la muestra i (x<0) y la i+1 (x≥0) se interpola linealmente para
    obtener el instante del cruce con precisión mejor que un paso.
    """
    i = np.nonzero((x[:-1] < 0) & (x[1:] >= 0))[0]
    fraccion = -x[i] / (x[i + 1] - x[i])
    return tiempos[i] + fraccion * (tiempos[i + 1] - tiempos[i])


def periodo_medido(tiempos: np.ndarray, angulos: np.ndarray) -> float:
    """Periodo medio: tiempo entre cruces ascendentes consecutivos por θ = 0."""
    cruces = cruces_ascendentes(tiempos, angulos)
    if len(cruces) < 2:
        raise ValueError("la simulación es demasiado corta: menos de dos cruces por cero")
    return float(np.mean(np.diff(cruces)))


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Periodo del péndulo: simulación vs teoría")
    parser.add_argument("--theta0", type=float, nargs="+", default=[5, 30, 90, 150],
                        help="amplitudes iniciales en grados")
    parser.add_argument("--duracion", type=float, default=20.0, help="segundos simulados")
    args = parser.parse_args(argv)

    modelo = cargar_modelo()
    inercia, masa, distancia, gravedad = parametros_fisicos(modelo)
    print(f"Modelo: I={inercia:.4f} kg·m²  m={masa:.3f} kg  d={distancia:.3f} m  "
          f"g={gravedad:.2f} m/s²  dt={modelo.opt.timestep} s")
    print(f"{'θ₀ (°)':>7} {'medido (s)':>11} {'exacto (s)':>11} {'err. exacto':>12} "
          f"{'T₀ (s)':>8} {'err. T₀':>9}")
    t0 = periodo_angulos_pequenos(modelo)
    for grados in args.theta0:
        theta0 = math.radians(grados)
        medido = periodo_medido(*simular(modelo, theta0, args.duracion))
        exacto = periodo_exacto(modelo, theta0)
        print(f"{grados:7.1f} {medido:11.5f} {exacto:11.5f} {abs(medido - exacto) / exacto:12.2e} "
              f"{t0:8.5f} {abs(medido - t0) / t0:9.2%}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
