"""Ejemplo 2.4 — Control en espacio operacional: empujar una pared.

El control en espacio operacional (OSC, Khatib 1987) manda directamente en
las coordenadas de la tarea x = (x, z) del efector, no en las joints:

    τ = Jᵀ·F + qfrc_bias − qfrc_passive          (F: fuerza en el efector)
    F = Λ·a + F_contacto                          Λ = (J M⁻¹ Jᵀ)⁻¹

Λ es la "masa aparente" del brazo vista desde el efector: con ella, una
aceleración deseada a en el espacio de la tarea se convierte en la fuerza
necesaria. El ejemplo hace control HÍBRIDO fuerza/posición:

  - eje X (normal a la pared): fuerza. F_x = F* + Ki·∫(F* − F_medida) − Λ·Dx·ẋ
  - eje Z (a lo largo):        posición. a_z = z̈* + Kp·(z* − z) + Kd·(ż* − ż)

Fases: 0–1 s aproximación por posición a 2 cm de la pared; desde 1 s empuja
con 10 N; desde 2 s, además, sube y baja 10 cm (senoide de 0.25 Hz).
La fuerza se mide con un sensor <touch> en la punta.

Uso (con el venv activado):
    python empujar_pared.py                     # pared sin fricción
    python empujar_pared.py --friccion 0.1      # con fricción: stick-slip
    python empujar_pared.py --friccion 0.1 --compensar
    python empujar_pared.py --visor
"""
import argparse
import math
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

RUTA_MODELO = Path(__file__).resolve().parent / "models" / "brazo_pared.xml"
FUERZA_OBJETIVO = 10.0           # N
X_APROXIMACION = 0.66            # m: 2 cm antes de tocar (cara de la pared − radio)
AMPLITUD, FRECUENCIA = 0.10, 0.25


def cargar(friccion: float = 0.0) -> mujoco.MjModel:
    """Carga el modelo; con friccion > 0 activa la fricción punta–pared (MjSpec)."""
    spec = mujoco.MjSpec.from_file(str(RUTA_MODELO))
    if friccion > 0:
        for nombre in ("pared", "punta"):
            g = spec.geom(nombre)
            g.condim = 3                   # normal + 2 direcciones de fricción
            g.friction[0] = friccion
    return spec.compile()


def referencia_z(t: float) -> tuple[float, float, float]:
    """(z*, ż*, z̈*): quieto hasta t = 2 s y luego una senoide."""
    if t < 2.0:
        return 0.0, 0.0, 0.0
    w, s = 2 * math.pi * FRECUENCIA, t - 2.0
    return (AMPLITUD * math.sin(w * s), AMPLITUD * w * math.cos(w * s),
            -AMPLITUD * w * w * math.sin(w * s))


@dataclass
class ControladorOSC:
    """Control híbrido fuerza/posición en espacio operacional."""
    kp: float = 400.0          # posición en Z (ωn = 20 rad/s)
    kd: float = 40.0
    ki_fuerza: float = 10.0    # integral del error de fuerza
    d_normal: float = 20.0     # amortiguamiento en X (1/s)
    mu_compensado: float = 0.0  # μ estimado para compensar la fricción (0 = no)
    integral: float = 0.0

    def calcular(self, modelo, datos, site: int, t: float) -> None:
        # Jacobiano de traslación del efector, filas X y Z (2×2).
        jacp = np.zeros((3, modelo.nv))
        mujoco.mj_jacSite(modelo, datos, jacp, None, site)
        J = jacp[[0, 2], :]
        # Λ = (J M⁻¹ Jᵀ)⁻¹. mj_solveM aplica M⁻¹ usando la factorización de MuJoCo.
        # Resuelve M·X = Jᵀ fila a fila (arrays contiguos): X[i] = M⁻¹·J[i].
        minv_jt = np.zeros((2, modelo.nv))
        mujoco.mj_solveM(modelo, datos, minv_jt, np.ascontiguousarray(J))
        lam = np.linalg.inv(J @ minv_jt.T)
        x = datos.site_xpos[site][[0, 2]]
        v = J @ datos.qvel
        f_medida = datos.sensordata[0]

        if t < 1.0:                      # aproximación: posición en X y Z
            a = 100.0 * (np.array([X_APROXIMACION, 0.0]) - x) - 20.0 * v
            fuerza = lam @ a
        else:
            z_ref, zd_ref, zdd_ref = referencia_z(t)
            self.integral += (FUERZA_OBJETIVO - f_medida) * modelo.opt.timestep
            a_z = zdd_ref + self.kp * (z_ref - x[1]) + self.kd * (zd_ref - v[1])
            # En X solo amortiguamiento (por Λ); la fuerza se suma aparte.
            fuerza = lam @ np.array([-self.d_normal * v[0], a_z])
            fuerza[0] += FUERZA_OBJETIVO + self.ki_fuerza * self.integral
            if self.mu_compensado:        # fricción esperada ≈ μ·N, contra el movimiento
                fuerza[1] += self.mu_compensado * f_medida * math.tanh(zd_ref / 0.01)
        datos.ctrl[:] = J.T @ fuerza + datos.qfrc_bias - datos.qfrc_passive


def simular(friccion: float = 0.0, compensar: bool = False, segundos: float = 8.0,
            con_visor: bool = False) -> dict:
    """Simula y devuelve las métricas desde t = 4 s (régimen permanente).

    Con ``con_visor`` abre el visor pasivo y simula en tiempo real.
    """
    modelo = cargar(friccion)
    datos = mujoco.MjData(modelo)
    mujoco.mj_resetDataKeyframe(modelo, datos, 0)
    visor = None
    if con_visor:
        import mujoco.viewer as visor_mujoco
        visor = visor_mujoco.launch_passive(modelo, datos)
    site = modelo.site("efector").id
    control = ControladorOSC(mu_compensado=friccion if compensar else 0.0)
    fuerzas, errores_z = [], []
    inicio = time.perf_counter()
    for _ in range(int(round(segundos / modelo.opt.timestep))):
        mujoco.mj_step1(modelo, datos)           # M, bias, jacobianos del estado actual
        control.calcular(modelo, datos, site, datos.time)
        mujoco.mj_step2(modelo, datos)
        if datos.time >= 4.0:
            fuerzas.append(datos.sensordata[0])
            errores_z.append(abs(referencia_z(datos.time)[0] - datos.site_xpos[site][2]))
        if visor is not None and round(datos.time * 1000) % 17 == 0:   # ~60 fotogramas/s
            visor.sync()
            time.sleep(max(0.0, datos.time - (time.perf_counter() - inicio)))
            if not visor.is_running():
                break
    if visor is not None:
        visor.close()
    f = np.array(fuerzas)
    return {"fuerza_media": float(f.mean()), "fuerza_std": float(f.std()),
            "fuerza_min": float(f.min()), "fuerza_max": float(f.max()),
            "error_z_max": float(max(errores_z))}


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="OSC: empujar una pared con 10 N")
    parser.add_argument("--friccion", type=float, default=0.0, help="μ punta–pared")
    parser.add_argument("--compensar", action="store_true", help="compensar μ·N en Z")
    parser.add_argument("--visor", action="store_true")
    args = parser.parse_args(argv)

    r = simular(args.friccion, args.compensar, segundos=20.0 if args.visor else 8.0,
                con_visor=args.visor)
    print(f"Fuerza objetivo {FUERZA_OBJETIVO} N, μ={args.friccion}"
          f"{' (compensada)' if args.compensar else ''}; métricas desde t = 4 s")
    print(f"fuerza: media={r['fuerza_media']:.3f} N  std={r['fuerza_std']:.3f} N  "
          f"[{r['fuerza_min']:.2f}, {r['fuerza_max']:.2f}] N")
    print(f"posición a lo largo de la pared: error máximo={1000 * r['error_z_max']:.2f} mm")
    return 0


if __name__ == "__main__":
    sys.exit(main())
