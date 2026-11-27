"""Ejemplo 1.5 — Generador de escenas aleatorias con MjSpec.

``MjSpec`` es la representación EDITABLE de un modelo: se construye o se
modifica desde código (añadir cuerpos, geoms, sites, materiales...) y luego se
compila a un ``MjModel``. Es la alternativa a escribir XML a mano cuando el
modelo depende de parámetros.

Este generador crea un recinto cuadrado con paredes y obstáculos (cajas y
cilindros) colocados al azar, cumpliendo tres reglas:
  - ningún obstáculo se sale del recinto;
  - entre dos obstáculos queda siempre un pasillo de al menos ``holgura`` m;
  - alrededor de los puntos de inicio y meta queda una zona libre.
Misma semilla = misma escena. Opcionalmente acopla (``MjSpec.attach``) un robot
diferencial en el punto de inicio. En la sección 5 se reutiliza con el TurtleBot3
y EasyNav.

Uso (con el venv activado):
    python generador_escenas.py --semilla 3 --visor
    python generador_escenas.py --semilla 3 --obstaculos 20 --salida escena.xml
    python generador_escenas.py --semilla 3 --robot --visor
"""
import argparse
import math
import random
import sys
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

RUTA_ROBOT = Path(__file__).resolve().parent / "models" / "robot_diferencial.xml"


@dataclass
class ConfigEscena:
    """Parámetros de la escena (unidades SI)."""
    lado: float = 6.0                     # el recinto va de −lado/2 a +lado/2 en X e Y
    n_obstaculos: int = 12
    radio_min: float = 0.15               # radio del círculo que envuelve cada obstáculo
    radio_max: float = 0.40
    altura: float = 0.5
    holgura: float = 0.35                 # pasillo mínimo entre obstáculos (y con las paredes)
    inicio: tuple[float, float] = (-2.3, -2.3)
    meta: tuple[float, float] = (2.3, 2.3)
    radio_libre: float = 0.6              # zona sin obstáculos alrededor de inicio y meta
    max_intentos: int = 10000


@dataclass
class Obstaculo:
    """Obstáculo en el plano: centro (x, y), radio envolvente, orientación y tipo."""
    x: float
    y: float
    radio: float
    yaw: float
    tipo: str                             # "caja" | "cilindro"


# ---------------------------------------------------------------------------
# 1. Muestreo: geometría plana pura, sin MuJoCo
# ---------------------------------------------------------------------------

def es_valido(c: Obstaculo, colocados: list[Obstaculo], cfg: ConfigEscena) -> bool:
    """Comprueba las tres reglas para un candidato, usando círculos envolventes.

    Si los círculos están separados, las geometrías reales (contenidas en
    ellos) también lo están: es una comprobación conservadora y barata.
    """
    limite = cfg.lado / 2 - cfg.holgura - c.radio
    if abs(c.x) > limite or abs(c.y) > limite:
        return False
    for zona in (cfg.inicio, cfg.meta):
        if math.dist((c.x, c.y), zona) < cfg.radio_libre + c.radio:
            return False
    return all(math.dist((c.x, c.y), (o.x, o.y)) >= c.radio + o.radio + cfg.holgura
               for o in colocados)


def muestrear_obstaculos(cfg: ConfigEscena, semilla: int) -> list[Obstaculo]:
    """Coloca ``cfg.n_obstaculos`` obstáculos por muestreo con rechazo.

    Se proponen posiciones al azar y se descartan las que incumplen alguna
    regla. ``random.Random(semilla)`` es un generador propio: no depende del
    estado global de ``random``, así que la escena es reproducible.
    Lanza RuntimeError si no caben (demasiados obstáculos para el recinto).
    """
    rng = random.Random(semilla)
    colocados: list[Obstaculo] = []
    for _ in range(cfg.max_intentos):
        if len(colocados) == cfg.n_obstaculos:
            break
        candidato = Obstaculo(x=rng.uniform(-cfg.lado / 2, cfg.lado / 2),
                              y=rng.uniform(-cfg.lado / 2, cfg.lado / 2),
                              radio=rng.uniform(cfg.radio_min, cfg.radio_max),
                              yaw=rng.uniform(0, math.pi),
                              tipo=rng.choice(["caja", "cilindro"]))
        if es_valido(candidato, colocados, cfg):
            colocados.append(candidato)
    if len(colocados) < cfg.n_obstaculos:
        raise RuntimeError(f"solo caben {len(colocados)} de {cfg.n_obstaculos} obstáculos "
                           f"con holgura {cfg.holgura} m: reduce n_obstaculos o la holgura")
    return colocados


# ---------------------------------------------------------------------------
# 2. Construcción del MjSpec
# ---------------------------------------------------------------------------

def quat_yaw(yaw: float) -> list[float]:
    """Cuaternión [w, x, y, z] de un giro ``yaw`` alrededor de Z."""
    return [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]


def construir_spec(cfg: ConfigEscena, obstaculos: list[Obstaculo]) -> mujoco.MjSpec:
    """Crea el MjSpec de la escena desde cero."""
    spec = mujoco.MjSpec()
    spec.modelname = "escena_aleatoria"
    # implicitfast: estable con los servos de velocidad rígidos del robot (ej. 1.4).
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST

    # --- Recursos: textura de cuadros para el suelo y materiales ---------------
    spec.add_texture(name="cuadros", type=mujoco.mjtTexture.mjTEXTURE_2D,
                     builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
                     rgb1=[0.25, 0.3, 0.35], rgb2=[0.35, 0.4, 0.45], width=512, height=512)
    suelo = spec.add_material(name="suelo", texrepeat=[cfg.lado, cfg.lado])
    # El índice mjTEXROLE_RGB indica que la textura da el color del material.
    suelo.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "cuadros"
    spec.add_material(name="obstaculo", rgba=[0.8, 0.45, 0.2, 1])
    spec.add_material(name="pared", rgba=[0.6, 0.6, 0.6, 1])

    mundo = spec.worldbody
    mundo.add_light(pos=[0, 0, 5], dir=[0, 0, -1], diffuse=[0.8, 0.8, 0.8])
    mundo.add_camera(name="cenital", pos=[0, 0, 1.4 * cfg.lado], quat=[1, 0, 0, 0])
    mundo.add_geom(name="suelo", type=mujoco.mjtGeom.mjGEOM_PLANE,
                   size=[cfg.lado / 2, cfg.lado / 2, 0.1], material="suelo")

    # --- Paredes: cuatro cajas finas en el borde --------------------------------
    medio, grosor = cfg.lado / 2, 0.05
    paredes = {"pared_norte": ([0, medio + grosor], [medio + 2 * grosor, grosor]),
               "pared_sur": ([0, -medio - grosor], [medio + 2 * grosor, grosor]),
               "pared_este": ([medio + grosor, 0], [grosor, medio]),
               "pared_oeste": ([-medio - grosor, 0], [grosor, medio])}
    for nombre, ((x, y), (sx, sy)) in paredes.items():
        mundo.add_geom(name=nombre, type=mujoco.mjtGeom.mjGEOM_BOX, material="pared",
                       pos=[x, y, cfg.altura / 2], size=[sx, sy, cfg.altura / 2])

    # --- Obstáculos: geoms del mundo (fijos) -------------------------------------
    for i, o in enumerate(obstaculos):
        if o.tipo == "caja":
            # Caja cuadrada cuyo círculo envolvente tiene radio o.radio: semilado r/√2.
            tipo, size = mujoco.mjtGeom.mjGEOM_BOX, [o.radio / math.sqrt(2)] * 2 + [cfg.altura / 2]
        else:
            tipo, size = mujoco.mjtGeom.mjGEOM_CYLINDER, [o.radio, cfg.altura / 2, 0]
        mundo.add_geom(name=f"obstaculo_{i:02d}", type=tipo, size=size, material="obstaculo",
                       pos=[o.x, o.y, cfg.altura / 2], quat=quat_yaw(o.yaw))

    # --- Sites de inicio y meta (sin física, visibles) ---------------------------
    for nombre, (x, y), rgba in (("inicio", cfg.inicio, [0.1, 0.8, 0.1, 0.5]),
                                 ("meta", cfg.meta, [0.9, 0.1, 0.1, 0.5])):
        mundo.add_site(name=nombre, pos=[x, y, 0.005], size=[cfg.radio_libre, 0.005, 0],
                       type=mujoco.mjtGeom.mjGEOM_CYLINDER, rgba=rgba)
    return spec


def acoplar_robot(spec: mujoco.MjSpec, cfg: ConfigEscena,
                  ruta_robot: Path = RUTA_ROBOT) -> None:
    """Acopla el robot diferencial en el punto de inicio, mirando hacia la meta.

    ``attach`` copia el árbol del robot dentro de un *frame* de la escena. El
    prefijo "robot_" evita choques de nombres (el robot y la escena podrían
    tener elementos con el mismo nombre).
    """
    rumbo = math.atan2(cfg.meta[1] - cfg.inicio[1], cfg.meta[0] - cfg.inicio[0])
    marco = spec.worldbody.add_frame(pos=[*cfg.inicio, 0.0], quat=quat_yaw(rumbo))
    spec.attach(mujoco.MjSpec.from_file(str(ruta_robot)), prefix="robot_", frame=marco)


def generar(cfg: ConfigEscena, semilla: int, robot: bool = False) -> mujoco.MjSpec:
    """Muestrea los obstáculos y construye la escena (con o sin robot)."""
    spec = construir_spec(cfg, muestrear_obstaculos(cfg, semilla))
    if robot:
        acoplar_robot(spec, cfg)
    return spec


# ---------------------------------------------------------------------------
# 3. Verificación con MuJoCo
# ---------------------------------------------------------------------------

def distancia_minima_obstaculos(modelo: mujoco.MjModel) -> float:
    """Menor distancia entre dos obstáculos, medida por MuJoCo.

    ``mj_geomDistance`` calcula la distancia real entre dos geoms (cajas y
    cilindros de verdad, no los círculos envolventes). Los obstáculos son
    geoms del mundo y nunca colisionan entre sí, pero se puede medir su
    separación igualmente.
    """
    datos = mujoco.MjData(modelo)
    mujoco.mj_forward(modelo, datos)
    ids = [i for i in range(modelo.ngeom) if modelo.geom(i).name.startswith("obstaculo_")]
    minima = math.inf
    for a in range(len(ids)):
        for b in range(a + 1, len(ids)):
            minima = min(minima, mujoco.mj_geomDistance(modelo, datos, ids[a], ids[b], 10.0, None))
    return minima


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Genera escenas aleatorias con MjSpec")
    parser.add_argument("--semilla", type=int, default=0)
    parser.add_argument("--obstaculos", type=int, default=ConfigEscena.n_obstaculos)
    parser.add_argument("--robot", action="store_true", help="acoplar el robot en el inicio")
    parser.add_argument("--salida", type=Path, default=None, help="guardar el MJCF generado")
    parser.add_argument("--visor", action="store_true")
    args = parser.parse_args(argv)

    cfg = ConfigEscena(n_obstaculos=args.obstaculos)
    spec = generar(cfg, args.semilla, robot=args.robot)
    modelo = spec.compile()
    print(f"semilla={args.semilla}  obstáculos={cfg.n_obstaculos}  ngeom={modelo.ngeom}  "
          f"nbody={modelo.nbody}  nu={modelo.nu}")
    print(f"distancia mínima entre obstáculos (MuJoCo): {distancia_minima_obstaculos(modelo):.3f} m "
          f"(holgura pedida {cfg.holgura} m)")

    if args.salida:
        # to_xml() convierte el MjSpec en MJCF. Necesita haber compilado antes.
        args.salida.write_text(spec.to_xml(), encoding="utf-8")
        print(f"MJCF guardado en {args.salida}")
    if args.visor:
        import mujoco.viewer as visor_mujoco
        visor_mujoco.launch(modelo)
    return 0


if __name__ == "__main__":
    sys.exit(main())
