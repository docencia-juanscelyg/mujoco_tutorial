"""Ejemplo 2.5 — Cámara simulada: localizar un cubo rojo en 3D.

Una cámara cenital ve la mesa. Con su imagen RGB y su imagen de profundidad
(ambas renderizadas por MuJoCo, sin pantalla):

  1. segmentar: píxeles "rojos" (umbral en RGB);
  2. retroproyectar: cada píxel rojo (u, v) con su profundidad z se convierte
     en un punto 3D en el marco de la cámara usando el modelo pinhole
     (focal f = (alto/2) / tan(fovy/2));
  3. pasar al mundo con la pose de la cámara (d.cam_xpos, d.cam_xmat);
  4. la media de esos puntos es el centro de la cara superior: restando medio
     lado se obtiene el centro del cubo.

Se compara con la posición real (d.xpos del cuerpo) para varias posiciones
aleatorias del cubo.

Uso (con el venv activado):
    python localizar_cubo.py                       # 10 posiciones aleatorias
    python localizar_cubo.py --semillas 50
    python localizar_cubo.py --guardar imagenes/   # RGB, profundidad y máscara (PNG)
"""
import os

os.environ.setdefault("MUJOCO_GL", "egl")      # render sin ventana

import argparse  # noqa: E402
import math  # noqa: E402
import sys  # noqa: E402
from pathlib import Path  # noqa: E402

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

RUTA_MODELO = Path(__file__).resolve().parent / "models" / "mesa.xml"
ANCHO, ALTO = 640, 480
MEDIO_LADO = 0.025                 # m (size del cubo en el MJCF)


def cargar() -> mujoco.MjModel:
    return mujoco.MjModel.from_xml_path(str(RUTA_MODELO))


def colocar_cubo(modelo, datos, semilla: int) -> np.ndarray:
    """Pone el cubo en un punto aleatorio de la mesa y lo deja asentarse.

    qpos del freejoint = [x, y, z, qw, qx, qy, qz]. Se elige x, y y un giro
    alrededor de Z; se simulan 0.2 s para que repose. Devuelve la posición real.
    """
    rng = np.random.default_rng(semilla)
    mujoco.mj_resetData(modelo, datos)
    j = modelo.jnt_qposadr[0]              # el freejoint es la única joint del modelo
    yaw = rng.uniform(0, math.pi / 2)
    datos.qpos[j:j + 3] = [rng.uniform(-0.4, 0.4), rng.uniform(-0.28, 0.28), 0.775 + MEDIO_LADO]
    datos.qpos[j + 3:j + 7] = [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
    for _ in range(100):
        mujoco.mj_step(modelo, datos)
    return datos.body("cubo_rojo").xpos.copy()


def renderizar(renderer: mujoco.Renderer, datos, camara: str) -> tuple[np.ndarray, np.ndarray]:
    """Devuelve (rgb uint8 alto×ancho×3, profundidad float32 alto×ancho en m).

    La profundidad de MuJoCo es la distancia al PLANO de la cámara (no al
    centro óptico): un plano paralelo da el mismo valor en toda la imagen.
    """
    renderer.update_scene(datos, camera=camara)
    rgb = renderer.render().copy()
    renderer.enable_depth_rendering()
    renderer.update_scene(datos, camera=camara)
    profundidad = renderer.render().copy()
    renderer.disable_depth_rendering()
    return rgb, profundidad


def segmentar_rojo(rgb: np.ndarray) -> np.ndarray:
    """Máscara booleana de píxeles rojos.

    Un umbral absoluto (G, B < 60) falla con la iluminación: la cara del cubo
    más iluminada se ve (235, 70, 70). Se usa un criterio RELATIVO: el rojo
    domina claramente sobre verde y azul. La madera (205, 156, 111) no pasa.
    """
    r, g, b = (rgb[..., i].astype(int) for i in range(3))
    return (r > 100) & (r > 2 * g) & (r > 2 * b)


def focal(fovy_grados: float, alto: int) -> float:
    """Focal en píxeles del modelo pinhole: f = (alto/2) / tan(fovy/2)."""
    return 0.5 * alto / math.tan(math.radians(fovy_grados) / 2)


def retroproyectar(u, v, z, f, ancho, alto) -> np.ndarray:
    """Píxeles (u, v) + profundidad z → puntos en el marco de la CÁMARA de MuJoCo.

    Convenio de MuJoCo: la cámara mira hacia −Z, +X a la derecha y +Y hacia
    arriba en la imagen. Las filas de la imagen crecen hacia ABAJO, de ahí el
    signo de Y. Se usa el centro del píxel (+0.5).
    """
    x = (u + 0.5 - ancho / 2) / f * z
    y = -(v + 0.5 - alto / 2) / f * z
    return np.stack([x, y, -z], axis=-1)


def a_mundo(puntos_camara: np.ndarray, datos, camara: str) -> np.ndarray:
    """p_mundo = cam_xpos + R·p_cam, con R = cam_xmat (orientación de la cámara)."""
    cam = datos.cam(camara)
    return cam.xpos + puntos_camara @ cam.xmat.reshape(3, 3).T


def localizar(modelo, datos, renderer, camara: str = "cenital"):
    """Estima el centro del cubo. Devuelve (posición, rgb, profundidad, máscara)."""
    rgb, profundidad = renderizar(renderer, datos, camara)
    mascara = segmentar_rojo(rgb)
    if not mascara.any():
        raise RuntimeError("no se ve ningún píxel rojo")
    v, u = np.nonzero(mascara)
    f = focal(modelo.cam_fovy[modelo.cam(camara).id], ALTO)
    puntos = a_mundo(retroproyectar(u, v, profundidad[v, u], f, ANCHO, ALTO), datos, camara)
    centro_cara = puntos.mean(axis=0)            # la cámara cenital ve la cara superior
    return centro_cara - np.array([0.0, 0.0, MEDIO_LADO]), rgb, profundidad, mascara


def guardar(carpeta: Path, rgb, profundidad, mascara) -> None:
    """Guarda las tres imágenes en PNG (Pillow: paquete python3-pil)."""
    from PIL import Image
    carpeta.mkdir(parents=True, exist_ok=True)
    Image.fromarray(rgb).save(carpeta / "rgb.png")
    # Profundidad a gris: cerca = claro. Se normaliza entre su mínimo y su máximo.
    p = (profundidad - profundidad.min()) / (np.ptp(profundidad) + 1e-9)
    Image.fromarray((255 * (1 - p)).astype(np.uint8)).save(carpeta / "profundidad.png")
    Image.fromarray((255 * mascara).astype(np.uint8)).save(carpeta / "mascara.png")


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Localiza el cubo rojo con la cámara")
    parser.add_argument("--semillas", type=int, default=10)
    parser.add_argument("--guardar", type=Path, default=None, help="carpeta para las imágenes")
    args = parser.parse_args(argv)

    modelo = cargar()
    datos = mujoco.MjData(modelo)
    print(f"Cámara cenital {ANCHO}×{ALTO}, fovy={modelo.cam_fovy[modelo.cam('cenital').id]}°")
    errores = []
    with mujoco.Renderer(modelo, ALTO, ANCHO) as renderer:
        for semilla in range(args.semillas):
            real = colocar_cubo(modelo, datos, semilla)
            estimado, rgb, prof, mascara = localizar(modelo, datos, renderer)
            error = float(np.linalg.norm(estimado - real))
            errores.append(error)
            if semilla < 3:
                print(f"semilla {semilla}: real={np.round(real, 3).tolist()}  "
                      f"estimado={np.round(estimado, 3).tolist()}  error={1000 * error:.1f} mm  "
                      f"({mascara.sum()} píxeles rojos)")
            if args.guardar and semilla == 0:
                guardar(args.guardar, rgb, prof, mascara)
    print(f"{args.semillas} posiciones: error medio={1000 * np.mean(errores):.2f} mm  "
          f"máximo={1000 * max(errores):.2f} mm")
    return 0


if __name__ == "__main__":
    sys.exit(main())
