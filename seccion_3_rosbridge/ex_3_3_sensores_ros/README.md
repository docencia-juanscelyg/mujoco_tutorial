[← Volver a la Sección 3 – ROSbridge propio](../README.md)

# Ejemplo 3.3 – Sensores en ROS 2: Imu, Image y LaserScan

> **Tipo de ejemplo:** paquete colcon `ament_python` con dos nodos ROS 2.

La escena del [ejemplo 2.5](../../seccion_2_robotica/ex_2_5_camaras/), ampliada con una plataforma giratoria con IMU y un lidar 2D, publica sus sensores con los mensajes estándar de ROS 2:
- `sensor_msgs/Imu`;
- `sensor_msgs/Image` y `CameraInfo`;
- `sensor_msgs/LaserScan`.

Un segundo nodo, que no sabe nada de MuJoCo, consume la cámara RGB-D y localiza el cubo rojo **a menos de 1 cm**. Funcionaría igual con una cámara real.

## Qué aprenderás
- A rellenar los mensajes de sensores de ROS 2 desde MuJoCo, incluido `Image` sin `cv_bridge`.
- El convenio de cámara de ROS (marco óptico: +Z delante, +Y abajo) frente al de MuJoCo, y la conversión entre ambos.
- Un lidar 2D con `mj_ray`.
- `CameraInfo` y la matriz K del modelo pinhole.
- A emparejar mensajes de topics distintos por sello de tiempo.
- Render offscreen dentro de un nodo: el contexto OpenGL vive en el hilo que lo crea.

## Requisitos previos
Ejemplos [2.5](../../seccion_2_robotica/ex_2_5_camaras/) (cámara y retroproyección) y [3.1](../ex_3_1_nodo_simulador/) (tiempo de simulación).

## Compilarlo
```bash
cd ~/mujoco_tutorial
source /opt/ros/rolling/setup.bash && source .venv/bin/activate
colcon build --base-paths src/mujoco_tutorial --packages-select ex_3_3_sensores_ros
source install/setup.bash
```

## Ejecutarlo
```bash
ros2 launch ex_3_3_sensores_ros sensores.launch.py rviz:=true
ros2 launch ex_3_3_sensores_ros sensores.launch.py semilla:=5      # otra posición del cubo
# otra terminal:
ros2 topic hz /camara/image_raw            # ≈ 5 Hz
ros2 topic echo /cubo/estimado             # estimación del detector
ros2 topic echo /cubo/pose                 # verdad del simulador
```

## Salida esperada
Con `semilla:=3` (`ros2 launch ex_3_3_sensores_ros sensores.launch.py rviz:=true semilla:=3`). RViz: impactos del láser (amarillo), cubo estimado (esfera roja) y marcos TF (`camara_optica`, `lidar`, `imu`, que gira):

![rviz](img/rviz.gif)

```
cubo real     = (-0.0572, 0.0281, 0.7749)
cubo estimado = (-0.0560, 0.0280, 0.7749)  error = 1.20 mm
imu: ω_z = 0.495 rad/s  |a| = 9.810 m/s²
scan: 181 rayos, mínimo 0.296 m a 24°
```
- El láser ve el distractor verde a 24° (atan(0.15/0.3) = 26.6° al centro de la caja).
- La IMU mide la velocidad de la plataforma (0.5 rad/s) y la gravedad. La componente centrípeta, ω²·r = 0.015 m/s², es pequeña.

## Estructura del ejemplo
```
ex_3_3_sensores_ros/
├── package.xml  setup.py  setup.cfg  resource/
├── img/rviz.gif
├── models/mesa_sensores.xml              # escena del 2.5 + plataforma con IMU + lidar
├── rviz/sensores.rviz
├── launch/sensores.launch.py             # simulador + detector (+ RViz)
├── ex_3_3_sensores_ros/
│   ├── geometria.py                      # funciones puras: láser, K, marco óptico, segmentación
│   ├── simulador_sensores.py             # nodo: física y publicación de sensores
│   └── detector_cubo.py                  # nodo: RGB-D + TF → PointStamped
└── test/
    ├── conftest.py                       # MUJOCO_GL=egl
    ├── test_unit_geometria.py
    └── test_sensores_launch.py
```

## Recorrido por los componentes

### `models/mesa_sensores.xml`
| Elemento | Significado |
|---|---|
| Mesa, cubo y distractores | Los del 2.5 |
| `<body name="plataforma">` con `<joint name="giro" axis="0 0 1">` y `<velocity name="giro" kv="1"/>` | Plataforma que gira a ω = `ctrl` (0.5 rad/s) |
| `<site name="imu" pos="0.06 0 0.01"/>` | IMU a 6 cm del eje |
| `<gyro>`, `<accelerometer>`, `<framequat>` sobre `imu` | Los tres datos de un `sensor_msgs/Imu` |
| `<site name="lidar" pos="-0.6 0 0.80"/>` | Origen del lidar, 5 cm sobre la mesa, mirando hacia +X |

### `ex_3_3_sensores_ros/geometria.py` (sin ROS)
| Función | Descripción |
|---|---|
| `MUJOCO_A_OPTICO` | diag(1, −1, −1): de cámara MuJoCo (mira hacia −Z, +Y arriba) a marco óptico de ROS (mira hacia +Z, +Y abajo) |
| `barrido_laser(m, d, site, angulos, alcance)` | Para cada ángulo, dirección = R_site·(cos a, sin a, 0) y `mj_ray(m, d, origen, dir, None, 1, -1, geomid)`. −1 o fuera de alcance → `inf` |
| `intrinsecos(fovy, ancho, alto)` | f = (alto/2)/tan(fovy/2), cx = ancho/2, cy = alto/2 |
| `matriz_k(f, cx, cy)` | K de `CameraInfo`, por filas |
| `pose_optica(cam_xpos, cam_xmat)` | Pose del marco óptico: R = cam_xmat·diag(1, −1, −1) |
| `retroproyectar_optico(u, v, z, fx, fy, cx, cy)` | ((u+½−cx)z/fx, (v+½−cy)z/fy, z), ya en convenio óptico: sin cambios de signo |
| `segmentar_rojo(rgb)` | El criterio relativo del 2.5 |

### `ex_3_3_sensores_ros/simulador_sensores.py`
| Elemento | Descripción |
|---|---|
| Parámetros | `semilla` (posición del cubo) y `velocidad_plataforma` (0.5 rad/s) |
| Hilo `bucle()` | `mj_step` + `mj_forward` cada 2 ms a ritmo de tiempo real. Por calendario simulado: `/clock` e IMU cada 10 ms, láser y pose del cubo cada 100 ms, cámara cada 200 ms |
| `mujoco.Renderer` | Se crea **dentro del hilo** que renderiza: el contexto OpenGL pertenece a ese hilo |
| `publicar_imu` | `d.sensor(nombre).data` de giroscopio, acelerómetro y cuaternión; TF dinámico `mundo → imu` |
| `publicar_scan` | `LaserScan` con `angle_min/max/increment`, `range_min/max` y `ranges` (181 valores) |
| `publicar_camara` | `Image(height, width, encoding="rgb8", step=ancho·3, data=rgb.tobytes())` y otra con `"32FC1"` para la profundidad; `CameraInfo` con `k`, `p` y distorsión nula. `frame_id = camara_optica` |
| `publicar_tf_estaticos` | `StaticTransformBroadcaster`: `mundo → camara_optica` (con `pose_optica`) y `mundo → lidar` |
| `publicar_cubo` | `PoseStamped` con la posición real, para evaluar al detector |
| `tiempo_ros(pasos, dt)` | Sellos a partir de pasos enteros (ver 3.1) |

### `ex_3_3_sensores_ros/detector_cubo.py`
| Elemento | Descripción |
|---|---|
| Suscripciones | `camara/camera_info`, y `camara/depth` + `camara/image_raw` con el **mismo** callback |
| `al_recibir_imagen` | Guarda cada `Image` en `pendientes[sello][encoding]` y procesa cuando el sello tiene `rgb8` y `32FC1`. Así no importa en qué orden lleguen |
| `procesar` | Segmentación → `retroproyectar_optico` con fx, fy, cx, cy de K → `buffer.lookup_transform("mundo", frame_id)` → media de los puntos − medio lado → `PointStamped` en `cubo/estimado` |

## Cómo funciona por dentro
```mermaid
flowchart LR
    subgraph SS["simulador_sensores"]
        R["Renderer"]
        CI["CameraInfo (K)"]
        TF["TF estático<br>mundo → camara_optica"]
    end
    subgraph DC["detector_cubo"]
        EM["emparejar por sello"] --> SEG["segmentar"]
        SEG --> RP["retroproyectar (K)"]
        RP --> LT["lookup_transform"]
        LT --> PS["PointStamped"]
    end
    R -->|"Image rgb8"| EM
    R -->|"Image 32FC1"| EM
    CI --> RP
    TF --> LT
```
**Dos convenios de cámara.** MuJoCo hereda el de OpenGL: mira hacia −Z con +Y arriba. ROS (REP 103) usa el marco **óptico**: +Z hacia delante, +Y hacia abajo y +X a la derecha, que coincide con el sentido de filas y columnas de la imagen. Publicar el TF del marco óptico deja la retroproyección sin signos raros, y el detector vale para cualquier cámara ROS.

**Emparejar mensajes.** La RGB y la profundidad viajan por topics distintos. Al principio el detector comparaba la RGB recibida con la última profundidad, pero la RGB llegaba antes y nunca coincidían. Guardar por sello lo resuelve. Para casos generales existe `message_filters`, con `TimeSynchronizer`.

## Tests
```bash
colcon test --base-paths src/mujoco_tutorial --packages-select ex_3_3_sensores_ros
colcon test-result --test-result-base build/ex_3_3_sensores_ros --verbose
```
| Test | Qué verifica |
|---|---|
| `test_unit_geometria.py` | El marco óptico de la cámara cenital mira hacia −Z del mundo, con +Y óptica hacia −Y del mundo. Centro de imagen → (0, 0, z). Matriz K. El láser ve el distractor verde a 0.28–0.34 m y un rayo sin obstáculo da `inf` |
| `test_sensores_launch.py` | **IMU**: ω_z = 0.5 ± 0.02 rad/s y \|a\| = √(g² + (ω²r)²) ± 0.05. **Scan**: 181 rayos, algún obstáculo < 1.2 m. **Cámara**: 640×480 `rgb8` a ≥ 4 Hz de tiempo simulado. **Detector**: error < 1 cm frente a `/cubo/pose` |

## Problemas frecuentes
| Síntoma | Causa y solución |
|---|---|
| El detector nunca publica | RGB y profundidad no se emparejan: compara por sello y no supongas el orden de llegada |
| `an OpenGL platform library has not been loaded` en el nodo | `MUJOCO_GL=egl` antes de importar `mujoco`, y el `Renderer` creado en el hilo que lo usa |
| La posición estimada sale reflejada | Mezcla de convenios de cámara: usa el marco óptico (Y abajo) en todo el detector |
| RViz no muestra el `LaserScan` | La QoS del display debe ser *Best Effort* (el topic usa `qos_profile_sensor_data`) |

## Para saber más
- [REP 103](https://www.ros.org/reps/rep-0103.html) (unidades y marcos) y [REP 104](https://ros.org/reps/rep-0104.html) (`CameraInfo`).
- [`sensor_msgs`](https://docs.ros.org/en/rolling/p/sensor_msgs/).
- [message_filters](https://github.com/ros2/message_filters), para sincronizar topics.
