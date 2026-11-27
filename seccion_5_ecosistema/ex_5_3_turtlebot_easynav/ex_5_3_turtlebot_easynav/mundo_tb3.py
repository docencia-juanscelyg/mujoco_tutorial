"""Funciones puras (sin ROS) del ejemplo 5.3: mundo, robot, mapa y láser.

- El recinto con obstáculos lo genera el generador del ejemplo 1.5, que se
  carga como módulo desde su fichero.
- El TurtleBot3 Burger se toma del repositorio robotis_mujoco_menagerie de
  ROBOTIS (Apache 2.0), clonado en src/Thirdparty. Se le hacen tres ajustes
  con MjSpec antes de acoplarlo (ver ``adaptar_tb3``).
- ``rasterizar`` convierte los obstáculos del MjModel en una rejilla de
  ocupación: es el mapa que usará EasyNav.
- ``barrido_lidar`` simula el LDS-01 con ``mj_multiRay``.

Todo se puede probar con pytest sin ROS.
"""
import importlib.util
import math
from pathlib import Path

import mujoco
import numpy as np

# Geometría del TurtleBot3 Burger (turtlebot3_burger.xml de ROBOTIS).
RADIO_RUEDA = 0.033          # m
SEPARACION_RUEDAS = 0.160    # m (ruedas en y = ±0.08)
POS_LIDAR = (-0.032, 0.0, 0.19)   # centro del LDS respecto a "base" (a ras de suelo)
PREFIJO = "tb3_"


def cargar_generador(ruta: Path):
    """Importa generador_escenas.py (ejemplo 1.5) desde su ruta, como un módulo.

    ``importlib.util.spec_from_file_location`` + ``exec_module`` es la forma
    estándar de importar un fichero que no está en ``sys.path``.
    """
    spec = importlib.util.spec_from_file_location("generador_escenas", str(ruta))
    modulo = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(modulo)
    return modulo


def adaptar_tb3(robot: mujoco.MjSpec, kv: float = 1.0) -> None:
    """Ajusta el MJCF de ROBOTIS para que ruede sin deslizar.

    1. La rueda loca (esfera) declara friction≈0 y condim=1, pero en un contacto
       MuJoCo usa el MÁXIMO de las dos geoms (FAQ #34): con el suelo acaba con
       μ = 1 y frena el robot. ``priority=1`` hace que mande la de la esfera.
    2. La malla de colisión del chasis llega al suelo: se desactiva y se sustituye
       por un cilindro que empieza 2 cm por encima.
    3. Servos de velocidad: kv 0.1 → ``kv`` (por defecto 1). Con kv = 0.1 la
       rueda se queda un 30 % por debajo de la consigna. En un actuador
       ``velocity``, gainprm[0] = kv y biasprm[2] = −kv.
    Además se añade el site "lidar" en el centro del LDS.
    """
    base = robot.body("base")
    for g in base.geoms:
        if g.type == mujoco.mjtGeom.mjGEOM_SPHERE:                # rueda loca
            g.priority = 1
        elif g.meshname == "burger_base" and g.contype != 0:      # malla de colisión
            g.contype, g.conaffinity = 0, 0
    base.add_geom(name="chasis_colision", type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                  size=[0.07, 0.08, 0], pos=[-0.032, 0, 0.10], group=3)
    for a in robot.actuators:
        a.gainprm[0] = kv
        a.biasprm[2] = -kv
    base.add_site(name="lidar", pos=list(POS_LIDAR), size=[0.01, 0, 0])


def construir_mundo(generador, ruta_tb3: Path, semilla: int, n_obstaculos: int = 12):
    """Escena del 1.5 + TurtleBot3 adaptado en el inicio, mirando hacia la meta.

    Devuelve (spec, cfg). Es lo mismo que ``generador.acoplar_robot`` pero con
    el robot ya modificado por ``adaptar_tb3``.
    """
    cfg = generador.ConfigEscena(n_obstaculos=n_obstaculos)
    spec = generador.construir_spec(cfg, generador.muestrear_obstaculos(cfg, semilla))
    robot = mujoco.MjSpec.from_file(str(ruta_tb3))
    adaptar_tb3(robot)
    marco = spec.worldbody.add_frame(pos=[*cfg.inicio, 0.0],
                                     quat=generador.quat_yaw(rumbo_inicial(cfg)))
    spec.attach(robot, prefix=PREFIJO, frame=marco)
    return spec, cfg


def rumbo_inicial(cfg) -> float:
    """Orientación inicial del robot: del inicio hacia la meta."""
    return math.atan2(cfg.meta[1] - cfg.inicio[1], cfg.meta[0] - cfg.inicio[0])


# ---------------------------------------------------------------------------
# Mapa de ocupación
# ---------------------------------------------------------------------------
def es_obstaculo(nombre: str) -> bool:
    return nombre.startswith("obstaculo_") or nombre.startswith("pared_")


def rasterizar(m: mujoco.MjModel, d: mujoco.MjData, lado: float,
               resolucion: float = 0.05, margen: float = 0.25):
    """Rejilla de ocupación de los obstáculos y paredes de la escena.

    Para el centro de cada celda se comprueba si cae dentro de alguna geom
    (caja o cilindro) pasándolo al marco local de la geom:
        p_local = Rᵀ (p − geom_xpos)
    caja: |x| ≤ sx + δ y |y| ≤ sy + δ;  cilindro: x² + y² ≤ (r + δ)².
    δ = resolucion/2 marca la celda como ocupada si la geom la toca (no solo si
    contiene su centro). Así, un impacto del láser en la superficie de un
    obstáculo cae siempre en una celda ocupada. Sin esa media celda, el AMCL
    de EasyNav (que cuenta los puntos que caen en celdas LETHAL) prefiere
    desplazar el robot unos centímetros para "meter" los puntos en las paredes:
    un sesgo de ~0.1 m (FAQ #36).
    Devuelve (rejilla int8 [filas, columnas] con 100 = ocupado y 0 = libre,
    origen (x, y) de la esquina inferior izquierda). Convenio de
    nav_msgs/OccupancyGrid: fila 0 abajo, x crece con la columna.
    """
    n = int(round((lado + 2 * margen) / resolucion))
    origen = (-lado / 2 - margen, -lado / 2 - margen)
    centros = origen[0] + (np.arange(n) + 0.5) * resolucion
    xx, yy = np.meshgrid(centros, centros)          # xx[fila, col], yy[fila, col]
    puntos = np.stack([xx.ravel(), yy.ravel(), np.zeros(xx.size)], axis=1)
    ocupado = np.zeros(xx.size, bool)
    delta = resolucion / 2
    for g in range(m.ngeom):
        if not es_obstaculo(m.geom(g).name):
            continue
        local = (puntos - d.geom_xpos[g]) @ d.geom_xmat[g].reshape(3, 3)  # = Rᵀ(p − c)
        s = m.geom_size[g]
        if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX:
            ocupado |= (np.abs(local[:, 0]) <= s[0] + delta) & (np.abs(local[:, 1]) <= s[1] + delta)
        elif m.geom_type[g] == mujoco.mjtGeom.mjGEOM_CYLINDER:
            ocupado |= local[:, 0] ** 2 + local[:, 1] ** 2 <= (s[0] + delta) ** 2
    rejilla = np.where(ocupado, 100, 0).astype(np.int8).reshape(n, n)
    return rejilla, origen


def celda(x: float, y: float, origen, resolucion: float):
    """(fila, columna) de la celda que contiene el punto (x, y)."""
    return int((y - origen[1]) // resolucion), int((x - origen[0]) // resolucion)


# ---------------------------------------------------------------------------
# Lidar
# ---------------------------------------------------------------------------
def barrido_lidar(m: mujoco.MjModel, d: mujoco.MjData, site: str, angulos: np.ndarray,
                  alcance_min: float, alcance_max: float, cuerpo_excluido: int) -> np.ndarray:
    """Distancias de un lidar 2D en el plano XY del site, con ``mj_multiRay``.

    mj_multiRay(m, d, origen, dirs (3·n), grupos, flg_static, cuerpo_excluido,
                geomid (n), dist (n), normal, n, cutoff)
    lanza todos los rayos desde el mismo punto en una sola llamada (mucho más
    rápido que n llamadas a mj_ray). Se excluye el cuerpo del robot para que el
    rayo no choque con la carcasa del propio LDS. Sin impacto o fuera de rango
    → +inf (convenio de sensor_msgs/LaserScan).
    """
    s = d.site(site)
    rot = s.xmat.reshape(3, 3)
    locales = np.stack([np.cos(angulos), np.sin(angulos), np.zeros_like(angulos)])
    dirs = np.ascontiguousarray((rot @ locales).T).ravel()
    n = len(angulos)
    geomid = np.zeros(n, np.int32)
    dist = np.zeros(n)
    mujoco.mj_multiRay(m, d, s.xpos.copy(), dirs, None, 1, cuerpo_excluido,
                       geomid, dist, None, n, alcance_max)
    return np.where((dist >= alcance_min) & (dist <= alcance_max), dist, np.inf)
