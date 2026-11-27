[← Volver a la Sección 3 – Rosbridge propio](../README.md)

# Ejemplo 3.1 – Nodo simulador: /clock y paso fijo

> **Tipo de ejemplo:** paquete colcon `ament_cmake` (C++) con un nodo ROS 2.

Primer paso del rosbridge propio: un nodo que simula el brazo con MuJoCo a **paso fijo de 1 ms** y lo conecta con ROS. Publica el tiempo de simulación en `/clock`, el estado en `/joint_states` a 100 Hz de tiempo simulado, y acepta mandos de posición por `/comandos`.

La física es **determinista**: no depende del reloj de pared ni del ritmo de ROS. El nodo puede ir a tiempo real, más rápido o lo más rápido posible, y los resultados son los mismos.

## Qué aprenderás
- A separar la simulación (librería sin ROS) del nodo (envoltorio), y por qué eso permite probarla.
- Tiempo de simulación en ROS 2: `/clock` con QoS de reloj y `use_sim_time` en el resto de nodos.
- Paso fijo frente a tiempo real: un hilo de simulación con `sleep_until` y un factor de tiempo real.
- A publicar `sensor_msgs/JointState` con sellos exactos, construidos desde el número de pasos.
- Concurrencia en `rclcpp`: el hilo de simulación y los callbacks del executor, con un `std::mutex`.

## Requisitos previos
Sección 2, sobre todo [2.3](../../seccion_2_robotica/ex_2_3_control_articular/) (el mismo brazo), y nivel intermedio de ROS 2: nodos, topics y parámetros.

## Compilarlo
```bash
cd ~/mujoco_tutorial
source /opt/ros/rolling/setup.bash && source .venv/bin/activate
colcon build --base-paths src/mujoco_tutorial --packages-up-to ex_3_1_nodo_simulador
source install/setup.bash
```

## Ejecutarlo
```bash
ros2 launch ex_3_1_nodo_simulador simulador.launch.py                 # tiempo real
ros2 launch ex_3_1_nodo_simulador simulador.launch.py factor_tiempo_real:=0.0
# otra terminal:
ros2 topic hz /joint_states
ros2 topic pub -r 10 /comandos std_msgs/msg/Float64MultiArray "{data: [0.5, -0.5]}"
ros2 topic echo /joint_states sensor_msgs/msg/JointState
```

## Salida esperada
Reposo y luego `/comandos = [0.5, -0.5]`, reproducido desde el `/joint_states` real que publica el nodo. El servo de posición deja el hombro unos 0.05 rad corto por la gravedad:

![simulador](img/simulador.gif)

```
[INFO] [simulador]: modelo …/brazo.xml: dt=0.0010 s, joint_states cada 10 pasos, factor 1.00

$ ros2 topic hz /joint_states
average rate: 99.974
	min: 0.010s max: 0.010s std dev: 0.00010s window: 99
```
Tras mandar `[0.5, -0.5]` durante 2.5 s:
```
stamp=4.610000000 name=['hombro', 'codo'] position=[0.4531, -0.5081] effort=[14.056, 2.437]
```
- El sello es tiempo **simulado** exacto, sin decimales espurios (4.610000000).
- El servo de posición deja el hombro unos 0.05 rad corto, porque no compensa la gravedad (ver [2.3](../../seccion_2_robotica/ex_2_3_control_articular/)).
- `effort` es el par de los actuadores.

## Estructura del ejemplo
```
ex_3_1_nodo_simulador/
├── img/simulador.gif    # imagen de «Salida esperada»
├── CMakeLists.txt  package.xml
├── models/brazo.xml                          # brazo 2 GDL con actuadores de posición
├── include/ex_3_1_nodo_simulador/simulador.hpp
├── src/
│   ├── simulador.cpp                         # clase Simulador (sin ROS)
│   └── nodo_simulador.cpp                    # nodo ROS 2
├── launch/simulador.launch.py
└── test/
    ├── test_unit_simulador.cpp               # determinismo, paso fijo
    └── test_nodo_simulador.launch.py         # /clock, sellos, frecuencia, mandos
```

## Recorrido por los componentes

### `models/brazo.xml`
El brazo del 2.3 con `<position kp="300" dampratio="1">`: el mando son ángulos. Las joints se llaman `hombro` y `codo`, los mismos nombres que usa el URDF del 3.2.

### `include/.../simulador.hpp` y `src/simulador.cpp` (sin ROS)
| Método | Descripción |
|---|---|
| `Simulador(ruta)` | Carga el modelo (`hola_mujoco::cargar_modelo`) y registra las joints de 1 GDL con su `jnt_qposadr` y su `jnt_dofadr`. Hace `mj_forward` inicial |
| `paso()` | `mj_step` y después `mj_forward`. `mj_step` deja las magnitudes derivadas (`site_xpos`, `qfrc_actuator`, sensores) calculadas con el estado de **antes** de integrar; `mj_forward` las pone al día con el `qpos` nuevo. Sin esto se publicaría la pose del site de hace 1 ms (lo destapó el 3.2) |
| `fijar_mando(v)` | `d->ctrl = v`. Lanza `std::invalid_argument` si `v.size() != nu` |
| `posiciones()`, `velocidades()`, `esfuerzos()` | `qpos`, `qvel` y `qfrc_actuator` de cada joint |
| `pose_site(nombre, pos, quat)` | `site_xpos` y `mju_mat2Quat(site_xmat)`. Lo usa el TF del 3.2 |

### `src/nodo_simulador.cpp`
| Elemento | Descripción |
|---|---|
| Parámetros | `modelo` (ruta MJCF; por defecto el brazo), `factor_tiempo_real` (1.0; 0 = lo más rápido), `periodo_estado` (0.01 s), `sites_tf` (lista de sites publicados como TF), `marco_mundo` (`mundo`) |
| `/clock` (`rosgraph_msgs/Clock`) | Se publica en **cada** paso con `rclcpp::ClockQoS()` (best effort, profundidad 1), la QoS estándar del reloj |
| `joint_states` (`sensor_msgs/JointState`) | Cada `periodo_estado/dt` = 10 pasos; incluye nombre, posición, velocidad y esfuerzo |
| `comandos` (`std_msgs/Float64MultiArray`) | El callback llama a `fijar_mando` bajo el mutex. Un tamaño incorrecto se ignora con un aviso |
| TF `mundo → mujoco/<site>` | Solo para los sites de `sites_tf` (los usa el 3.2) |
| `bucle()` (hilo propio) | Paso, `/clock` y, si toca, estado. Después `sleep_until(inicio + t_sim/factor)`. El executor de ROS (`rclcpp::spin`) atiende los mandos en paralelo |
| `tiempo_ros()` | `pasos × dt` en nanosegundos enteros: los sellos no acumulan error de redondeo |

## Cómo funciona por dentro
```mermaid
sequenceDiagram
    participant S as Hilo de simulación (1 kHz simulado)
    participant X as mutex
    participant E as Executor de ROS (rclcpp::spin)
    loop cada paso
        S->>X: lock
        S->>S: mj_step y publicar /clock
        Note right of S: cada 10 pasos: /joint_states (+ TF)
        S->>X: unlock
        S->>S: sleep_until(inicio + t_sim / factor)
    end
    Note over S: factor = 0: sin espera (lo más rápido)
    E->>X: callback /comandos: lock
    E->>E: ctrl = mando
    E->>X: unlock
```
- **Paso fijo**: la física siempre avanza 1 ms por paso, vaya el reloj de pared como vaya. Por eso es reproducible: con la misma secuencia de mandos en los mismos pasos, el estado es idéntico bit a bit.
- **`/clock`**: los nodos que lo consumen deben tener `use_sim_time:=true`. Entonces `now()` devuelve el tiempo simulado, y sus temporizadores corren en tiempo simulado aunque la simulación vaya 10 veces más rápida que el reloj.
- **Determinismo y ROS**: los mandos llegan de forma asíncrona, así que en qué paso se aplica cada uno depende del sistema. La física sí es determinista, como demuestra el gtest.

## Tests
```bash
colcon test --base-paths src/mujoco_tutorial --packages-select ex_3_1_nodo_simulador
colcon test-result --test-result-base build/ex_3_1_nodo_simulador --verbose
```
| Test | Qué verifica |
|---|---|
| `test_unit_simulador` | Joints `hombro` y `codo`; 1000 pasos = 1 s. Tras cada paso, la pose del site coincide con la cinemática del `qpos` actual (< 1e-12). Mando de tamaño incorrecto → excepción. **Determinismo**: dos ejecuciones con los mismos mandos dan posiciones **exactamente** iguales. El servo lleva el brazo a ±0.1 rad del mando. El site del efector está en x = 0.9 con el brazo horizontal |
| `test_nodo_simulador.launch.py` | `/clock` avanza en múltiplos **exactos** de 1 ms. Sellos de `/joint_states` separados **exactamente** 10 ms. Frecuencia de reloj de pared entre 85 y 115 Hz (tiempo real). Un mando `[0.5, −0.5]` deja el brazo a ±0.1 rad |

## Problemas frecuentes
| Síntoma | Causa y solución |
|---|---|
| Los nodos con `use_sim_time` no avanzan | No reciben `/clock`: revisa la QoS (el suscriptor debe aceptar *best effort*) y el `ROS_DOMAIN_ID` |
| El simulador va lento y `/joint_states` llega a menos de 100 Hz | El paso de física tarda más que dt/factor. Baja el factor o simplifica el modelo |
| Dos simuladores a la vez (300 Hz en `ros2 topic hz`) | Quedó una instancia vieja: `pgrep -x nodo_simulador` |
| `recompile with -fPIC` al enlazar | La librería estática reutilizada debe tener `POSITION_INDEPENDENT_CODE ON` (ver el 0.4) |

## Para saber más
- [ROS 2: tiempo de simulación y `/clock`](https://design.ros2.org/articles/clock_and_time.html).
- [rclcpp: QoS predefinidas](https://docs.ros.org/en/rolling/Concepts/Intermediate/About-Quality-of-Service-Settings.html) (`ClockQoS`, `SensorDataQoS`).
- `mujoco_ros2_control`, que hace lo mismo dentro de ros2_control (sección 4).
