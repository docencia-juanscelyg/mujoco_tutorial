"""Ejemplo 1.1 (Python) — Bucle de simulación en tiempo real con visor.

``mj_step`` avanza la física tan rápido como puede: el péndulo de 1 ms por paso
simula miles de segundos por segundo de reloj. Para VERLO a velocidad real hay
que frenar el bucle y sincronizar el tiempo simulado con el reloj de pared:

    while visor.is_running():
        mj_step(...)                       # avanza dt de simulación
        visor.sync()                       # copia el estado al visor
        dormir lo que falte para que reloj ≈ datos.time

El visor "pasivo" (``mujoco.viewer.launch_passive``) dibuja en otro hilo y
deja el bucle en nuestras manos (a diferencia de ``mujoco.viewer.launch``,
que lo controla todo).

Uso (con el venv activado):
    python visor_pendulo.py                     # visor, suelta el péndulo a 60°
    python visor_pendulo.py --theta0 120
    python visor_pendulo.py --sin-visor --segundos 2   # mismo bucle sin ventana
"""
import argparse
import math
import sys
import time

import mujoco

from pendulo import cargar_modelo


class RelojTiempoReal:
    """Mantiene el tiempo simulado alineado con el reloj de pared.

    ``esperar(t_sim)`` duerme hasta que hayan pasado ``t_sim`` segundos de
    reloj desde que se creó el objeto. Si la simulación va retrasada, no duerme.
    """

    def __init__(self):
        self.inicio = time.perf_counter()

    def esperar(self, t_sim: float) -> None:
        adelanto = t_sim - (time.perf_counter() - self.inicio)
        if adelanto > 0:
            time.sleep(adelanto)

    def transcurrido(self) -> float:
        return time.perf_counter() - self.inicio


def bucle_sin_visor(modelo, datos, segundos: float) -> float:
    """Simula ``segundos`` en tiempo real sin ventana. Devuelve el tiempo de reloj usado."""
    reloj = RelojTiempoReal()
    # Para no llamar a sleep en cada paso de 1 ms, se agrupan los pasos en
    # bloques de 1/60 s (un "fotograma"). Se cuentan PASOS enteros en vez de
    # comparar tiempos: datos.time acumula errores de redondeo (1.9999999999999)
    # y una comparación del tipo `time < 2.0` podría no terminar nunca.
    pasos_totales = int(round(segundos / modelo.opt.timestep))
    pasos_por_fotograma = max(1, int(round(1 / 60 / modelo.opt.timestep)))
    hechos = 0
    while hechos < pasos_totales:
        for _ in range(min(pasos_por_fotograma, pasos_totales - hechos)):
            mujoco.mj_step(modelo, datos)
            hechos += 1
        reloj.esperar(datos.time)
    return reloj.transcurrido()


def bucle_con_visor(modelo, datos) -> None:
    """Bucle interactivo: simula en tiempo real hasta cerrar la ventana."""
    import mujoco.viewer as visor_mujoco   # alias: ver docs/FAQ.md (UnboundLocalError)

    with visor_mujoco.launch_passive(modelo, datos) as visor:
        reloj = RelojTiempoReal()
        pasos_por_fotograma = max(1, int(round(1 / 60 / modelo.opt.timestep)))
        while visor.is_running():
            for _ in range(pasos_por_fotograma):
                mujoco.mj_step(modelo, datos)
            visor.sync()                  # el visor lee el estado aquí, no durante mj_step
            reloj.esperar(datos.time)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Péndulo en tiempo real")
    parser.add_argument("--theta0", type=float, default=60.0, help="amplitud inicial (grados)")
    parser.add_argument("--sin-visor", action="store_true", help="no abrir ventana")
    parser.add_argument("--segundos", type=float, default=2.0,
                        help="duración con --sin-visor (s simulados)")
    args = parser.parse_args(argv)

    modelo = cargar_modelo()
    datos = mujoco.MjData(modelo)
    datos.qpos[0] = math.radians(args.theta0)
    mujoco.mj_forward(modelo, datos)      # posiciones de los cuerpos para el primer dibujo

    if args.sin_visor:
        reloj = bucle_sin_visor(modelo, datos, args.segundos)
        print(f"simulado={datos.time:.3f} s  reloj={reloj:.3f} s  "
              f"factor={datos.time / reloj:.3f}")
    else:
        bucle_con_visor(modelo, datos)
    return 0


if __name__ == "__main__":
    sys.exit(main())
