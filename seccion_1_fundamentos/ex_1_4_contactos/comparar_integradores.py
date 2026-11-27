"""Ejemplo 1.4 — Integradores de MuJoCo: precisión frente a estabilidad.

``mj_step`` integra las ecuaciones del movimiento con el método de
``m.opt.integrator``. Tres escenarios con el péndulo de
``models/pendulo_integradores.xml`` y un paso grande (10 ms) muestran que no
hay un integrador "mejor" para todo:

  1. conservativo   sin rozamiento: ¿se conserva la energía?
  2. amortiguado    damping = 300 en la bisagra (muy rígido)
  3. servo rígido   actuador de velocidad con kv = 300

Si la simulación diverge, MuJoCo emite el aviso BADQACC, cuenta el evento
en ``d.warning`` y REINICIA el estado. Así lo detecta el script.

Los cambios se hacen sobre el MjModel ya compilado: opciones, damping y
activación de actuadores se pueden modificar en tiempo de ejecución.

Uso (con el venv activado):
    python comparar_integradores.py
    python comparar_integradores.py --dt 0.002
"""
import argparse
import math
import sys
from pathlib import Path

import mujoco

RUTA_MODELO = Path(__file__).resolve().parent / "models" / "pendulo_integradores.xml"
INTEGRADORES = {
    "Euler": mujoco.mjtIntegrator.mjINT_EULER,
    "implicit": mujoco.mjtIntegrator.mjINT_IMPLICIT,
    "implicitfast": mujoco.mjtIntegrator.mjINT_IMPLICITFAST,
    "RK4": mujoco.mjtIntegrator.mjINT_RK4,
}
ESCENARIOS = ("conservativo", "amortiguado", "servo rígido")


def preparar(escenario: str, integrador: str, dt: float) -> tuple[mujoco.MjModel, mujoco.MjData]:
    """Carga el péndulo y lo configura para el escenario y el integrador pedidos."""
    modelo = mujoco.MjModel.from_xml_path(str(RUTA_MODELO))
    modelo.opt.integrator = INTEGRADORES[integrador]
    modelo.opt.timestep = dt
    modelo.dof_damping[0] = 300.0 if escenario == "amortiguado" else 0.0
    # Grupo 1 = el freno. Bit a 1 = desactivado.
    modelo.opt.disableactuator = 0 if escenario == "servo rígido" else 1 << 1
    datos = mujoco.MjData(modelo)
    datos.qpos[0] = math.radians(60)
    mujoco.mj_forward(modelo, datos)          # calcula la energía inicial
    return modelo, datos


def ejecutar(escenario: str, integrador: str, dt: float = 0.01,
             segundos: float = 30.0) -> dict:
    """Simula y devuelve {"estable", "deriva_energia", "theta_final"}.

    deriva_energia: máximo de |E(t) − E(0)| / |E(0)| (solo tiene sentido en el
    escenario conservativo, donde la energía debería mantenerse).
    """
    modelo, datos = preparar(escenario, integrador, dt)
    energia_0 = datos.energy.sum()            # potencial + cinética
    deriva = 0.0
    for _ in range(int(round(segundos / dt))):
        mujoco.mj_step(modelo, datos)
        deriva = max(deriva, abs(datos.energy.sum() - energia_0) / abs(energia_0))
    divergencias = datos.warning[mujoco.mjtWarning.mjWARN_BADQACC].number
    return {"estable": divergencias == 0, "deriva_energia": deriva,
            "theta_final": float(datos.qpos[0])}


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Compara los integradores de MuJoCo")
    parser.add_argument("--dt", type=float, default=0.01, help="paso de integración (s)")
    args = parser.parse_args(argv)

    print(f"dt = {args.dt} s, 30 s simulados, péndulo soltado a 60°")
    print(f"{'escenario':>13} {'integrador':>13} {'¿estable?':>10} {'deriva E':>10} "
          f"{'θ final (rad)':>14}")
    for escenario in ESCENARIOS:
        for integrador in INTEGRADORES:
            r = ejecutar(escenario, integrador, args.dt)
            deriva = f"{r['deriva_energia']:.1e}" if escenario == "conservativo" else "-"
            print(f"{escenario:>13} {integrador:>13} {'sí' if r['estable'] else 'NO':>10} "
                  f"{deriva:>10} {r['theta_final']:14.4f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
