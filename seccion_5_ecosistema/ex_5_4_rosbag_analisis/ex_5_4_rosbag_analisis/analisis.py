"""Análisis numérico de señales grabadas (sin ROS): perfil de excitación,
interpolación, RMSE, retardo por correlación cruzada y ruido.

Todas las señales son arrays de numpy muestreados en instantes t (s).
"""
import math

import numpy as np


# ---------------------------------------------------------------------------
# Excitación: la misma para la simulación y para el "robot real"
# ---------------------------------------------------------------------------
def excitacion(t: float) -> tuple[float, float]:
    """Ángulos objetivo (hombro, codo) en el instante t.

    0–4 s: escalones (respuesta transitoria); 4–12 s: barrido en frecuencia
    (chirp de 0.2 a 1.5 Hz), que excita la dinámica en un rango de frecuencias.
    """
    if t < 2.0:
        return -0.5, 0.6
    if t < 4.0:
        return 0.3, -0.4
    tau = t - 4.0
    f0, f1, T = 0.2, 1.5, 8.0
    fase = 2 * math.pi * (f0 * tau + (f1 - f0) * tau ** 2 / (2 * T))   # ∫ f(τ) dτ
    return 0.4 * math.sin(fase), -0.3 + 0.4 * math.sin(fase + 1.0)


# ---------------------------------------------------------------------------
# Métricas
# ---------------------------------------------------------------------------
def remuestrear(t: np.ndarray, x: np.ndarray, t_ref: np.ndarray) -> np.ndarray:
    """x(t) interpolada linealmente en los instantes t_ref (np.interp)."""
    return np.interp(t_ref, t, x)


def rmse(a: np.ndarray, b: np.ndarray) -> float:
    return float(np.sqrt(np.mean((a - b) ** 2)))


def retardo(referencia: np.ndarray, retrasada: np.ndarray, dt: float, max_retardo: float) -> float:
    """Retardo (s) de `retrasada` respecto a `referencia`, ambas con paso dt.

    Se buscan los k ∈ [0, max_retardo/dt] que maximizan la correlación cruzada
    de las DERIVADAS (centradas): Σ a'(i) · b'(i + k). Derivar quita la
    componente lenta común y deja un pico más nítido.
    """
    a = np.diff(referencia)
    b = np.diff(retrasada)
    a, b = a - a.mean(), b - b.mean()
    n = len(a)
    k_max = int(round(max_retardo / dt))
    correlaciones = [np.dot(a[:n - k], b[k:]) / (n - k) for k in range(k_max + 1)]
    return float(np.argmax(correlaciones)) * dt


def desplazar(x: np.ndarray, retardo_s: float, dt: float) -> np.ndarray:
    """x adelantada `retardo_s` (compensa un retardo); el final se rellena con el último valor."""
    k = int(round(retardo_s / dt))
    if k == 0:
        return x.copy()
    return np.concatenate([x[k:], np.full(k, x[-1])])


def ruido(x: np.ndarray) -> float:
    """Desviación típica del ruido blanco de una señal suave muestreada densamente.

    Para ruido blanco σ, la segunda diferencia x[i+1] − 2x[i] + x[i−1] tiene
    varianza 6σ² (la señal suave apenas contribuye): σ ≈ std(Δ²x)/√6.
    """
    return float(np.std(np.diff(x, 2)) / math.sqrt(6))
