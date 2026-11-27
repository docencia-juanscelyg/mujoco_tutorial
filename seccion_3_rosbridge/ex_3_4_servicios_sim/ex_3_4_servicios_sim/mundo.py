"""Mundo editable (sin ROS): simular, pausar, reiniciar y añadir objetos.

``MjSpec`` (ejemplo 1.5) permite añadir cuerpos y ``spec.recompile(m, d)``
devuelve un modelo y unos datos nuevos CONSERVANDO el estado de lo que ya
existía (tiempo, posiciones y velocidades). El nodo ROS solo envuelve esta clase.
"""
import numpy as np
import mujoco

RADIO = 0.05


class Mundo:

    def __init__(self, ruta_mjcf: str, semilla: int = 0):
        self.ruta = ruta_mjcf
        self.rng = np.random.default_rng(semilla)
        self.reiniciar()

    def reiniciar(self) -> None:
        """Vuelve al mundo inicial: t = 0 y sin objetos añadidos.

        Se recarga el MjSpec desde el fichero (no basta con mj_resetData: los
        objetos añadidos forman parte del modelo).
        """
        self.spec = mujoco.MjSpec.from_file(self.ruta)
        self.m = self.spec.compile()
        self.d = mujoco.MjData(self.m)
        mujoco.mj_forward(self.m, self.d)
        self.objetos: list[str] = []
        self.pausado = False

    def anadir_esfera(self) -> str:
        """Añade una esfera en una posición aleatoria a 0.5 m de altura."""
        nombre = f"objeto_{len(self.objetos)}"
        x, y = self.rng.uniform(-0.8, 0.8, size=2)
        cuerpo = self.spec.worldbody.add_body(name=nombre, pos=[x, y, 0.5])
        cuerpo.add_freejoint()
        cuerpo.add_geom(type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[RADIO, 0, 0], mass=0.2,
                        rgba=[*self.rng.uniform(0.2, 1.0, size=3), 1.0])
        # recompile: modelo nuevo y datos nuevos con el estado anterior copiado.
        self.m, self.d = self.spec.recompile(self.m, self.d)
        # recompile copia el estado (qpos, qvel, time...), pero no las magnitudes
        # derivadas (xpos...): mj_forward las calcula sin avanzar el tiempo.
        mujoco.mj_forward(self.m, self.d)
        self.objetos.append(nombre)
        return nombre

    def paso(self) -> bool:
        """Avanza un paso si no está en pausa. Devuelve si ha avanzado."""
        if self.pausado:
            return False
        mujoco.mj_step(self.m, self.d)
        mujoco.mj_forward(self.m, self.d)   # xpos del estado actual (ver ejemplo 3.1)
        return True

    def posiciones(self) -> dict[str, np.ndarray]:
        return {n: self.d.body(n).xpos.copy() for n in self.objetos}
