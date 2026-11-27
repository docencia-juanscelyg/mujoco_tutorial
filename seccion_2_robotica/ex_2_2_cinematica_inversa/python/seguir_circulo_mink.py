"""Ejemplo 2.2 (Python) — El Panda sigue un círculo con mink.

mink (github.com/kevinzakka/mink) plantea la cinemática inversa como un
problema de optimización: en cada paso busca la velocidad articular v que
mejor cumple varias TAREAS ponderadas, respetando LÍMITES:

    tareas:  FrameTask    "el TCP en la pose objetivo"   (coste alto)
             PostureTask  "parecerse a la postura home"   (coste bajo: resuelve
                                                           la redundancia de 7 GDL)
    límites: ConfigurationLimit (rangos de las joints)

y resuelve un QP con ``mink.solve_ik`` (solver "daqp"). Luego integra
q ← q + v·dt.

El script sigue un círculo de 10 cm de radio en el plano YZ en dos modos:
  cinemático  solo la IK (q se escribe directamente): mide la calidad de la IK.
  dinámico    la q de la IK se manda a los actuadores de posición del Panda y
              MuJoCo simula la física: aparece el retraso de los servos.

Uso (con el venv activado):
    python seguir_circulo_mink.py                 # los dos modos
    python seguir_circulo_mink.py --visor         # modo dinámico en el visor
"""
import argparse
import math
import sys
import time

import mink
import mujoco
import numpy as np

RADIO, PERIODO, DT = 0.10, 4.0, 0.01        # m, s, s (IK a 100 Hz)


def cargar_panda() -> mujoco.MjModel:
    """Panda de Menagerie con un site "tcp" añadido entre los dedos.

    El modelo de Menagerie no trae sites; se añade con MjSpec (ejemplo 1.5)
    a 10.34 cm de la brida de la mano, el punto central de la pinza.
    """
    import mujoco_menagerie as mm
    info = mm.get("franka_emika_panda")
    spec = mujoco.MjSpec.from_file(str(info.xml(info.default_scene)))
    spec.body("hand").add_site(name="tcp", pos=[0, 0, 0.1034], size=[0.01, 0.01, 0.01],
                               rgba=[1, 0, 0, 1])
    return spec.compile()


class SeguidorCirculo:
    """IK con mink: tareas, límites y la trayectoria circular."""

    def __init__(self, modelo: mujoco.MjModel):
        self.modelo = modelo
        self.configuracion = mink.Configuration(modelo)   # copia propia de qpos + MjData
        self.tarea_tcp = mink.FrameTask("tcp", "site", position_cost=1.0,
                                        orientation_cost=0.5, lm_damping=1e-6)
        self.postura = mink.PostureTask(modelo, cost=1e-2)
        self.limites = [mink.ConfigurationLimit(modelo)]

    def reiniciar(self, datos: mujoco.MjData) -> None:
        """Pone el robot en "home" y fija el círculo delante del TCP."""
        mujoco.mj_resetDataKeyframe(self.modelo, datos, 0)
        mujoco.mj_forward(self.modelo, datos)
        self.configuracion.update(datos.qpos)
        self.postura.set_target_from_configuration(self.configuracion)
        tcp = datos.site("tcp")
        self.orientacion = tcp.xmat.reshape(3, 3).copy()   # se mantiene fija
        # El círculo pasa por la posición inicial del TCP (ángulo 0).
        self.centro = tcp.xpos.copy() - np.array([0.0, RADIO, 0.0])

    def objetivo(self, t: float) -> np.ndarray:
        a = 2 * math.pi * t / PERIODO
        return self.centro + np.array([0.0, RADIO * math.cos(a), RADIO * math.sin(a)])

    def paso(self, t: float) -> np.ndarray:
        """Resuelve la IK para el objetivo en t, integra y devuelve la nueva q."""
        destino = mink.SE3.from_rotation_and_translation(
            mink.SO3.from_matrix(self.orientacion), self.objetivo(t))
        self.tarea_tcp.set_target(destino)
        v = mink.solve_ik(self.configuracion, [self.tarea_tcp, self.postura], DT,
                          solver="daqp", limits=self.limites)
        self.configuracion.integrate_inplace(v, DT)
        return self.configuracion.q.copy()


def seguir(modelo, dinamico: bool, vueltas: int = 2, visor=None) -> np.ndarray:
    """Recorre el círculo y devuelve el error de posición del TCP en cada paso (m).

    Se descarta la primera vuelta (arranque) para medir el régimen permanente.
    """
    datos = mujoco.MjData(modelo)
    seguidor = SeguidorCirculo(modelo)
    seguidor.reiniciar(datos)
    errores = []
    inicio = time.perf_counter()
    for k in range(1, int(vueltas * PERIODO / DT) + 1):
        t = k * DT
        q = seguidor.paso(t)
        if dinamico:
            datos.ctrl[:7] = q[:7]              # actuadores de posición de las 7 joints
            while datos.time < t - 1e-9:        # simular hasta t con el paso del modelo
                mujoco.mj_step(modelo, datos)
            posicion = datos.site("tcp").xpos
        else:
            posicion = seguidor.configuracion.data.site("tcp").xpos
        errores.append(np.linalg.norm(posicion - seguidor.objetivo(t)))
        if visor is not None:
            visor.sync()
            time.sleep(max(0.0, t - (time.perf_counter() - inicio)))
            if not visor.is_running():
                break
    return np.array(errores[int(PERIODO / DT):])


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="El Panda sigue un círculo con mink")
    parser.add_argument("--visor", action="store_true", help="ver el modo dinámico")
    args = parser.parse_args(argv)

    modelo = cargar_panda()
    if args.visor:
        import mujoco.viewer as visor_mujoco
        datos = mujoco.MjData(modelo)
        with visor_mujoco.launch_passive(modelo, datos) as visor:
            seguir(modelo, dinamico=True, vueltas=100, visor=visor)
        return 0

    print(f"Círculo r={RADIO} m, periodo {PERIODO} s, IK a {1 / DT:.0f} Hz (2.ª vuelta)")
    for nombre, dinamico in (("cinemático", False), ("dinámico", True)):
        e = seguir(modelo, dinamico)
        print(f"{nombre:>11}: error máximo={1000 * e.max():.2f} mm  "
              f"RMS={1000 * math.sqrt(np.mean(e ** 2)):.2f} mm")
    return 0


if __name__ == "__main__":
    sys.exit(main())
