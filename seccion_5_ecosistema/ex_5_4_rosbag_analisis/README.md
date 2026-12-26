[← Volver a la Sección 5 – Ecosistema ROS sobre MuJoCo](../README.md)

# Ejemplo 5.4 – rosbag2: análisis simulación frente a robot real

> **Tipo de ejemplo:** paquete colcon `ament_python`: un nodo, un launch que graba con `ros2 bag record` y un script de análisis con `rosbag2_py`.

El flujo habitual para validar un simulador es:
1. ejecutar la misma excitación en el robot y en la simulación;
2. grabar ambas con rosbag2;
3. comparar.

Como no hay robot físico, se **emula**: el mismo brazo de MuJoCo con lo que suele separar a un robot de su modelo:
- masas un 15 % mayores;
- doble de amortiguamiento;
- 30 ms de latencia de actuación;
- ruido de encoder (σ = 2 mrad).

Así se sabe qué debería encontrar el análisis. Lo encuentra:
- **retardo de 30 ms**;
- **ruido de 2.1–2.4 mrad**;
- tras compensar el retardo, el error baja de 54 a 8.5 mrad.

Ese error restante es la diferencia de modelo.

## Qué aprenderás
- A grabar topics con `ros2 bag record` desde un launch y a cerrarlo bien (SIGINT al terminar el experimento).
- A leer bags desde Python con `rosbag2_py.SequentialReader` y `rclpy.serialization.deserialize_message`.
- Qué sello usar: el de la **cabecera** (tiempo simulado, comparable entre ejecuciones) frente al de **grabación** (reloj de pared).
- A diseñar una excitación (escalones + barrido en frecuencia).
- A medir lo que separa simulación y realidad: RMSE, retardo por correlación cruzada, ruido por segunda diferencia y error residual tras compensar.
- A cambiar parámetros numéricos de un `MjModel` ya compilado (masas, amortiguamiento).

## Requisitos previos
- Ejemplos [2.3](../../seccion_2_robotica/ex_2_3_control_articular/) (servos de posición y gravedad) y [3.1](../../seccion_3_rosbridge/ex_3_1_nodo_simulador/) (sellos de tiempo simulado).
- `ros-rolling-ros2bag` y `ros-rolling-rosbag2-storage-mcap`, que vienen con `ros-rolling-desktop`.

## Compilarlo
```bash
cd ~/mujoco_tutorial
source /opt/ros/rolling/setup.bash && source .venv/bin/activate
colcon build --base-paths src/mujoco_tutorial --packages-select ex_5_4_rosbag_analisis
source install/setup.bash
```

## Ejecutarlo
```bash
mkdir -p /tmp/bags && cd /tmp/bags
ros2 launch ex_5_4_rosbag_analisis grabar.launch.py variante:=sim  bag:=sim     # 13 s
ros2 launch ex_5_4_rosbag_analisis grabar.launch.py variante:=real bag:=real
ros2 bag info real
ros2 run ex_5_4_rosbag_analisis analizar_bags sim real --figura comparacion.png
```
Las bags también se pueden reproducir: `ros2 bag play real`, y en otra terminal `ros2 topic echo /joint_states sensor_msgs/msg/JointState`.

## Salida esperada
```
$ ros2 bag info real
Storage id:        mcap
Duration:          11.989482102s
Messages:          2400
Topic information: Topic: /comando | Type: sensor_msgs/msg/JointState | Count: 1200 | Serialization Format: cdr
                   Topic: /joint_states | Type: sensor_msgs/msg/JointState | Count: 1200 | Serialization Format: cdr

$ ros2 run ex_5_4_rosbag_analisis analizar_bags sim real --figura comparacion.png
sim : 1200 joint_states, 1200 comandos, 0.01–12.00 s (100.0 Hz)
real: 1200 joint_states, 1200 comandos, 0.01–12.00 s (100.0 Hz)
              RMSE   retardo  RMSE comp.     ruido  seg. sim  seg. real
hombro      54.4mr      30ms       8.5mr    2.07mr    79.9mr    127.1mr
codo        53.7mr      30ms       6.2mr    2.35mr    70.0mr    121.2mr
figura: comparacion.png
```
![comparacion](img/comparacion.png)

- **RMSE** sim–real: 54 mrad. Casi todo es el **retardo**: la curva naranja va desplazada.
- **RMSE comp.**: compensado el retardo, quedan 6–8 mrad. Es la diferencia de masas y amortiguamiento, visible en la sobreoscilación de los escalones.
- **Ruido**: 2.1–2.4 mrad estimados frente a 2.0 inyectados. Se mide en el tramo en reposo de 1 a 2 s, donde el brazo está quieto.
- **seg. sim / seg. real**: error de seguimiento del comando. Lo dominan el retardo del propio servo (PD sin anticipación) y el error por gravedad.

## Estructura del ejemplo
```
ex_5_4_rosbag_analisis/
├── package.xml  setup.py  setup.cfg  resource/
├── img/comparacion.png
├── models/brazo_vertical.xml          # brazo de 2 GDL con servos de posición
├── ex_5_4_rosbag_analisis/
│   ├── analisis.py                    # excitación y métricas (sin ROS)
│   ├── robot_emulado.py               # nodo: variante sim o real, publica /comando y /joint_states
│   └── analizar_bags.py               # lee dos bags con rosbag2_py y las compara
├── launch/grabar.launch.py            # robot_emulado + ros2 bag record
└── test/
    ├── test_unit_analisis.py
    └── test_grabar_analizar.py
```

## Recorrido por los componentes

### `models/brazo_vertical.xml`
| Elemento | Significado |
|---|---|
| `<joint axis="0 -1 0" damping="0.5" armature="0.01"/>` | Articulaciones en el plano vertical XZ, con amortiguamiento viscoso |
| Cápsulas de 1.0 kg (0.4 m) y 0.6 kg (0.35 m) | Brazo y antebrazo |
| `<position kp="150" kv="6"/>` | Servos de posición: ζ ≈ 0.55 en el hombro. Con kp = 40 el hombro se hundía 0.1 rad por la gravedad |
| `integrator="implicitfast"` | Estable con servos rígidos (FAQ #25) |

### `analisis.py` (sin ROS)
| Función | Descripción | Cómo |
|---|---|---|
| `excitacion(t)` | Objetivos (hombro, codo) | 0–4 s: dos escalones (transitorio). 4–12 s: chirp de 0.2 a 1.5 Hz con fase 2π(f₀τ + (f₁ − f₀)τ²/2T) |
| `remuestrear(t, x, t_ref)` | Señales de dos bags a la misma rejilla | `np.interp` |
| `rmse(a, b)` | Error cuadrático medio | √mean((a − b)²) |
| `retardo(ref, b, dt, máx)` | Desfase de b respecto a ref | Máximo de Σ a′(i)·b′(i + k)/(n − k) para k ≥ 0, con las **derivadas** centradas: el pico es más nítido que con las señales |
| `desplazar(x, r, dt)` | Compensa un retardo | Adelanta k = r/dt muestras |
| `ruido(x)` | σ de ruido blanco | La segunda diferencia de ruido blanco tiene varianza 6σ²: σ ≈ std(Δ²x)/√6 |

### `robot_emulado.py`
| Elemento | Descripción |
|---|---|
| Parámetros | `variante` (`sim`/`real`), `duracion` (12 s), `factor_tiempo_real`, `semilla` |
| Modelo "real" | `m.body_mass *= 1.15`, `m.body_inertia *= 1.15`, `m.dof_damping *= 2`: valores numéricos del `MjModel` compilado, sin recompilar |
| Latencia | Cola (`collections.deque`) de 15 pasos (30 ms / 2 ms) entre el objetivo y `d.ctrl` |
| Ruido | `rng.normal(0, 0.002)` sumado a la posición publicada, no a la física |
| Bucle | Pasos enteros a tiempo real. Cada 5 pasos (100 Hz) publica `/comando` y `/joint_states` (`sensor_msgs/JointState`, con cabecera) con sello de tiempo simulado desde 0 |
| Arranque | Espera 1 s antes de empezar, para que `ros2 bag record` descubra los topics. Termina solo al acabar la excitación |

### `launch/grabar.launch.py`
| Acción | Descripción |
|---|---|
| `ExecuteProcess(ros2 bag record -s mcap -o <bag> --topics /joint_states /comando)` | Graba en MCAP, el formato por defecto en Rolling. En Rolling los topics van tras `--topics` |
| `robot_emulado` | Con `variante` y `duracion` |
| `RegisterEventHandler(OnProcessExit(robot → Shutdown))` | Al terminar el robot se cierra el launch, que manda SIGINT a `ros2 bag record`: así escribe el índice y cierra bien el fichero |

### `analizar_bags.py`
| Paso | API |
|---|---|
| Abrir | `rosbag2_py.SequentialReader().open(StorageOptions(uri, storage_id=""), ConverterOptions("", ""))`. Con `storage_id` vacío detecta el formato |
| Tipos | `get_all_topics_and_types()` → `rosidl_runtime_py.utilities.get_message(tipo)` |
| Filtrar | `set_filter(StorageFilter(topics=[...]))` |
| Leer | `read_next_ext()` → (topic, bytes CDR, sello de recepción, sello de envío) y `deserialize_message(bytes, tipo)`. Desde rosbag2 0.36 ya no existe `read_next()` (FAQ #46) |
| Tiempo | Sello de la **cabecera** (simulado). El de grabación es de pared y distinto en cada ejecución |
| Comparar | Rejilla de 100 Hz desde 0.1 s. Por articulación: RMSE, retardo (máx. 0.2 s), RMSE compensado, ruido en [1, 2) s y seguimiento del comando |
| Figura | matplotlib con backend `Agg`: señales arriba y error real − sim abajo |

## Cómo funciona por dentro
```mermaid
flowchart LR
    EX["excitacion(t)"] --> RS["robot_emulado<br>variante=sim"]
    EX --> RR["robot_emulado variante=real<br>masa×1.15, b×2, +30 ms, +ruido"]
    RS -->|"/comando, /joint_states"| B1["ros2 bag record<br>sim/"]
    RR -->|"/comando, /joint_states"| B2["ros2 bag record<br>real/"]
    B1 --> SR
    B2 --> SR
    subgraph AN["analizar_bags"]
        direction TB
        SR["SequentialReader"] --> DS["deserialize"]
        DS --> IN["np.interp a 100 Hz"]
        IN --> ME["métricas"]
    end
```
- **Por qué dos sellos.** En una bag, cada mensaje lleva el instante en que se grabó (reloj de pared) y, si tiene cabecera, el sello de quien lo publicó. Para comparar dos ejecuciones grabadas en momentos distintos sirve el de la cabecera, que aquí es tiempo simulado y empieza en 0 en las dos.
- **Por qué compensar el retardo antes de juzgar el modelo.** Un retardo puro de 30 ms en una señal de 1.5 Hz y 0.4 rad produce un error de hasta 0.4·2π·1.5·0.03 ≈ 0.11 rad, mayor que cualquier error de masas. Primero se estima y se quita la latencia; lo que queda dice si el modelo dinámico es bueno.
- **Correlación de derivadas.** La correlación de las señales tiene un pico ancho (las posiciones son suaves). La de sus derivadas, más estrecho: resuelve el retardo a la muestra (10 ms).

## Tests
```bash
colcon test --base-paths src/mujoco_tutorial --packages-select ex_5_4_rosbag_analisis
colcon test-result --test-result-base build/ex_5_4_rosbag_analisis --verbose
```
| Test | Qué verifica |
|---|---|
| `test_unit_analisis.py` | Excitación continua al entrar en el chirp. Retardos de 0, 30 y 70 ms recuperados con ruido (error ≤ 1 muestra). Desplazar compensa exactamente una señal suave retrasada. Ruido estimado 0.002 ± 15 %. Interpolación |
| `test_grabar_analizar.py` (~30 s) | Graba las dos variantes con `ros2 launch` y analiza con `ros2 run` (caja negra, salida de texto). ≥ 1150 mensajes por topic a 100 ± 1 Hz. Retardo 30 ± 10 ms. RMSE compensado < RMSE/2. Ruido 2 mrad ± 50 %. Figura PNG > 10 kB |

## Problemas frecuentes
| Síntoma | Causa y solución |
|---|---|
| `ros2: error: unrecognized arguments: /joint_states /comando` | En Rolling, `ros2 bag record --topics /a /b` |
| La bag queda sin índice o `ros2 bag info` falla | `ros2 bag record` se mató con SIGKILL: hay que pararlo con SIGINT (Ctrl+C o cerrando el launch) |
| `No storage could be initialized for the input URI` | La ruta no es una bag (o no se llegó a crear). Comprueba con `ros2 bag info` |
| Faltan los primeros mensajes en la bag | `ros2 bag record` descubre los topics periódicamente (`-p`, 100 ms por defecto). El nodo espera 1 s antes de empezar |
| El retardo sale mayor que la latencia | Con servos blandos, la dinámica añade desfase. Con kp = 40 salía 40 ms en el hombro |

## Para saber más
- [rosbag2](https://github.com/ros2/rosbag2): `ros2 bag record/play/info/convert`, y `rosbag2_py` en `rosbag2_py/test`.
- [MCAP](https://mcap.dev/): formato y herramientas (Foxglove lo abre directamente).
- Identificación de sistemas: con estas mismas bags se podrían ajustar masa y amortiguamiento minimizando el RMSE compensado (p. ej. `scipy.optimize.least_squares` sobre simulaciones de MuJoCo).
