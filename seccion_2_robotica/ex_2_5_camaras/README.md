[← Volver a la Sección 2 – Robótica con MuJoCo (sin ROS)](../README.md)

# Ejemplo 2.5 – Cámaras: localizar un objeto en 3D

> **Tipo de ejemplo:** Python **sin ROS**. Solo necesita el venv; ni colcon ni `source` de ROS.

Una cámara cenital simulada observa una mesa con un cubo rojo y dos distractores. Solo con su imagen RGB y su imagen de profundidad, renderizadas por MuJoCo sin pantalla, el programa:
1. detecta el cubo por su color;
2. reconstruye en 3D los píxeles detectados con el modelo pinhole;
3. estima la posición del cubo con un error **menor de 1 cm**.

La escena se reutiliza en el ejemplo 3.3, donde la cámara se publica como `sensor_msgs/Image`.

## Qué aprenderás
- Render *offscreen* con `mujoco.Renderer` y EGL: imagen RGB e imagen de profundidad.
- Qué mide exactamente la profundidad de MuJoCo: distancia al **plano** de la cámara.
- El modelo pinhole: focal a partir de `fovy` y retroproyección de píxeles a 3D.
- El convenio de ejes de las cámaras de MuJoCo (miran hacia −Z, +Y arriba) y cómo pasar al mundo con `cam_xpos` y `cam_xmat`.
- Segmentación por color robusta a la iluminación.

## Requisitos previos
Ejemplo [0.1](../../seccion_0_instalacion/ex_0_1_requisitos/), con EGL en verde, y [1.2](../../seccion_1_fundamentos/ex_1_2_mjcf/).

## Ejecutarlo
```bash
source ~/mujoco_tutorial/.venv/bin/activate
cd ~/mujoco_tutorial/src/mujoco_tutorial/seccion_2_robotica/ex_2_5_camaras
python localizar_cubo.py                       # 10 posiciones aleatorias
python localizar_cubo.py --semillas 50
python localizar_cubo.py --guardar imagenes/   # rgb.png, profundidad.png, mascara.png
python -m mujoco.viewer --mjcf=models/mesa.xml # la escena en el visor
```

## Salida esperada
Vista lateral de la escena y lo que ve la cámara cenital: RGB, profundidad (más claro = más cerca) y máscara del rojo:

![localizar_cubo](img/localizar_cubo.png)

```
Cámara cenital 640×480, fovy=50.0°
semilla 0: real=[-0.184, -0.257, 0.775]  estimado=[-0.184, -0.257, 0.774]  error=0.5 mm  (513 píxeles rojos)
semilla 1: real=[0.369, -0.2, 0.775]  estimado=[0.37, -0.2, 0.774]  error=1.1 mm  (515 píxeles rojos)
semilla 2: real=[-0.161, 0.176, 0.775]  estimado=[-0.161, 0.176, 0.774]  error=0.8 mm  (517 píxeles rojos)
10 posiciones: error medio=0.62 mm  máximo=1.32 mm
```

## Estructura del ejemplo
```
ex_2_5_camaras/
├── img/localizar_cubo.png
├── models/mesa.xml           # mesa, cubo rojo (freejoint), distractores, 2 cámaras
├── localizar_cubo.py         # render, segmentación, retroproyección, evaluación
├── pytest.ini  COLCON_IGNORE
└── test/
    ├── conftest.py           # MUJOCO_GL=egl antes de importar mujoco
    └── test_localizar_cubo.py
```

## Recorrido por los componentes

### `models/mesa.xml`
| Elemento | Significado |
|---|---|
| `<visual><global offwidth offheight/>` | Tamaño máximo del *framebuffer* offscreen: debe ser ≥ que el render pedido |
| `<geom name="mesa">` | Tablero de 1.0 × 0.7 m con la superficie a z = 0.75 m |
| `<body name="cubo_rojo"><freejoint/>` | Cubo de 5 cm; el script lo coloca al azar |
| `distractor_verde`, `distractor_azul` | Objetos que la segmentación debe ignorar |
| `<camera name="cenital" pos="0 0 1.95" xyaxes="1 0 0 0 1 0" fovy="50"/>` | A 1.2 m sobre la mesa. `xyaxes` da los ejes X e Y de la cámara en el mundo; mira hacia −Z, es decir, hacia abajo |
| `<camera name="lateral" .../>` | Vista diagonal para el README |

### `localizar_cubo.py`
| Función | Qué hace | Cómo |
|---|---|---|
| `colocar_cubo(modelo, datos, semilla)` | Posición aleatoria en la mesa | `qpos` del freejoint = [x, y, z, qw, qx, qy, qz] con giro aleatorio en Z; 0.2 s de simulación para que repose |
| `renderizar(renderer, datos, camara)` | RGB y profundidad | `update_scene(datos, camera=...)` + `render()`; `enable_depth_rendering()` para la profundidad |
| `segmentar_rojo(rgb)` | Máscara | R > 100, R > 2G y R > 2B: un criterio relativo que aguanta las variaciones de brillo |
| `focal(fovy, alto)` | f en píxeles | f = (alto/2) / tan(fovy/2). `fovy` es el campo de visión **vertical** |
| `retroproyectar(u, v, z, f, ancho, alto)` | Píxel → punto en el marco de la cámara | x = (u + ½ − W/2)·z/f; y = −(v + ½ − H/2)·z/f; −z. Signo de Y: las filas crecen hacia abajo |
| `a_mundo(p, datos, camara)` | Cámara → mundo | p_mundo = `cam_xpos` + `cam_xmat`·p_cam |
| `localizar(...)` | Estimación final | Media de los puntos rojos (cara superior) menos medio lado en Z |
| `guardar(carpeta, ...)` | PNG de RGB, profundidad y máscara | Pillow (`python3-pil`) |

## Cómo funciona por dentro: del píxel al mundo
```mermaid
flowchart LR
    PX["píxel (u, v) + profundidad z<br>imagen: u hacia la derecha, v hacia abajo"] --> PC["p_c = z·((u+½−W/2)/f, −(v+½−H/2)/f, −1)<br>marco de la cámara MuJoCo:<br>mira hacia −Z, +Y arriba"]
    PC --> PW["p = cam_xpos + R·p_c<br>R = cam_xmat (3×3)"]
    PW --> MUNDO["punto en el mundo"]
```
**Profundidad de MuJoCo**: es z, la distancia al **plano** de la cámara, que es justo lo que pide la fórmula pinhole. No es la distancia euclídea al centro óptico. Por eso la mesa da 1.2 m en toda la imagen.

## Tests
```bash
python -m pytest
```
| Test | Qué verifica |
|---|---|
| `test_focal` | Con fovy = 90°, f = alto/2 |
| `test_retroproyectar_centro_y_esquina` | El centro va sobre el eje −Z; arriba a la izquierda queda en −X, +Y |
| `test_profundidad_es_distancia_al_plano` | La mesa mide 1.2 m tanto cerca del centro como cerca del borde |
| `test_segmentacion_ignora_mesa_y_distractores` | El rojo iluminado se detecta; madera, verde y azul no |
| `test_error_menor_de_1cm_en_20_posiciones` | **Error < 1 cm** en 20 posiciones aleatorias |
| `test_script` | El script con 5 semillas: máximo < 10 mm y tres PNG guardados |

## Problemas frecuentes
| Síntoma | Causa y solución |
|---|---|
| `an OpenGL platform library has not been loaded` | `MUJOCO_GL=egl` se fijó **después** de importar `mujoco`. Fíjalo antes (ver `test/conftest.py`) |
| `ValueError: Image width ... > framebuffer width` | Aumenta `offwidth`/`offheight` en `<visual><global>` |
| La segmentación pierde el objeto con ciertas luces | Umbrales absolutos: usa criterios relativos o HSV |
| La posición 3D sale «espejada» | Olvidar el signo de Y (filas hacia abajo) o que la cámara mira hacia −Z |

## Para saber más
- [MuJoCo: `mujoco.Renderer`](https://mujoco.readthedocs.io/en/stable/python.html#rendering) y [`<camera>`](https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-camera).
- Hartley y Zisserman, *Multiple View Geometry*, cap. 6 (cámara pinhole).
