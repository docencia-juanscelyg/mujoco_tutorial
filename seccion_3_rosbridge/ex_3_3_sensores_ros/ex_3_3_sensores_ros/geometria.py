"""Funciones puras (sin ROS) del ejemplo: láser, cámara y marcos.

Separadas de los nodos para poder probarlas con pytest sin arrancar ROS.
"""
import math

import mujoco
import numpy as np

# MuJoCo y ROS usan convenios distintos para las cámaras:
#   MuJoCo:            mira hacia −Z, +X derecha, +Y ARRIBA
#   ROS (óptico, REP 103/104): mira hacia +Z, +X derecha, +Y ABAJO
# Pasar de uno a otro es girar 180° alrededor de X: diag(1, −1, −1).
MUJOCO_A_OPTICO = np.diag([1.0, -1.0, -1.0])


def barrido_laser(modelo, datos, site: str, angulos: np.ndarray, alcance: float) -> np.ndarray:
    """Distancias de un lidar 2D: un rayo por ángulo en el plano XY del site.

    mj_ray(m, d, origen, dirección, grupos, flg_static, cuerpo_excluido, geomid)
    devuelve la distancia al primer geom visible, o −1 si no corta nada.
    Fuera de alcance se devuelve +inf (convenio de sensor_msgs/LaserScan).
    """
    s = datos.site(site)
    origen = s.xpos.copy()
    rot = s.xmat.reshape(3, 3)
    distancias = np.full(len(angulos), np.inf)
    geomid = np.zeros(1, np.int32)
    for i, a in enumerate(angulos):
        direccion = rot @ np.array([math.cos(a), math.sin(a), 0.0])
        d = mujoco.mj_ray(modelo, datos, origen, direccion, None, 1, -1, geomid)
        if 0 <= d <= alcance:
            distancias[i] = d
    return distancias


def intrinsecos(fovy_grados: float, ancho: int, alto: int) -> tuple[float, float, float]:
    """(f, cx, cy) del modelo pinhole de una cámara de MuJoCo (píxeles cuadrados)."""
    f = 0.5 * alto / math.tan(math.radians(fovy_grados) / 2)
    return f, ancho / 2.0, alto / 2.0


def matriz_k(f: float, cx: float, cy: float) -> list[float]:
    """Matriz K de sensor_msgs/CameraInfo (3×3 por filas)."""
    return [f, 0.0, cx, 0.0, f, cy, 0.0, 0.0, 1.0]


def pose_optica(cam_xpos: np.ndarray, cam_xmat: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Pose (posición, cuaternión w,x,y,z) del marco ÓPTICO de ROS de una cámara de MuJoCo."""
    rot = cam_xmat.reshape(3, 3) @ MUJOCO_A_OPTICO
    quat = np.zeros(4)
    mujoco.mju_mat2Quat(quat, rot.flatten())
    return cam_xpos.copy(), quat


def retroproyectar_optico(u, v, z, fx, fy, cx, cy) -> np.ndarray:
    """Píxel + profundidad → punto en el marco ÓPTICO (x derecha, y abajo, z delante)."""
    return np.stack([(u + 0.5 - cx) / fx * z, (v + 0.5 - cy) / fy * z, z], axis=-1)


def segmentar_rojo(rgb: np.ndarray) -> np.ndarray:
    """Igual que en el ejemplo 2.5: el rojo domina sobre verde y azul."""
    r, g, b = (rgb[..., i].astype(int) for i in range(3))
    return (r > 100) & (r > 2 * g) & (r > 2 * b)
