[← Volver a la Sección 5 – Ecosistema ROS sobre MuJoCo](../README.md)

# Ejemplo 5.2 – MoveIt Servo: teleoperación sin colisionar

> **Tipo de ejemplo:** paquete colcon `ament_python`. Reutiliza el robot, el MJCF y los controladores del [5.1](../ex_5_1_moveit_pick_place/). MoveIt Servo está compilado desde fuente en `src/Thirdparty`.

**MoveIt Servo** convierte en tiempo real órdenes de velocidad del efector (un *twist*, como el de un joystick) en mandos articulares:
- usa el jacobiano;
- vigila singularidades, límites articulares y colisiones con la escena de planificación;
- los manda al controlador a 100 Hz.

Aquí el Panda de MuJoCo se teleopera con un perfil de mandos:
- adelante, derecha e izquierda: Servo sigue la velocidad pedida con un error < 7 %;
- bajar hacia la mesa más de lo que cabe: Servo **frena y se detiene a 14 mm del tablero** sin que el robot lo toque.

## Qué aprenderás
- La arquitectura de Servo: `servo_node`, `~/delta_twist_cmds`, `~/switch_command_type`, `~/status`, y por qué no necesita `move_group`.
- A mandar trayectorias al `JointTrajectoryController` por **topic** (no por acción), que es lo que hace Servo.
- A añadir objetos a la escena de colisión de un nodo con `PlanningSceneMonitor` publicando en `/collision_object`.
- Cómo escala Servo la velocidad cerca de singularidades y colisiones, y su principal limitación: no mira la dirección del mando.
- A medir velocidades en **tiempo simulado** (sellos de TF), no con el reloj de pared.

## Requisitos previos
- Ejemplo [5.1](../ex_5_1_moveit_pick_place/) compilado: aporta URDF, MJCF y `controladores.yaml`.
- `moveit_servo` compilado desde `src/Thirdparty/moveit2` (checkout disperso, commit en [versions.yaml](../../versions.yaml), `fuentes.moveit_servo`). En Rolling no está por apt.

## Compilarlo
```bash
cd ~/mujoco_tutorial
source /opt/ros/rolling/setup.bash && source .venv/bin/activate
colcon build --base-paths src/mujoco_tutorial --packages-up-to ex_5_2_moveit_servo
source install/setup.bash
```

## Ejecutarlo
```bash
ros2 launch ex_5_2_moveit_servo servo.launch.py                          # visor MuJoCo + RViz + perfil de mandos
ros2 launch ex_5_2_moveit_servo servo.launch.py headless:=true rviz:=false
```
Con mandos propios (`teleoperar:=false`):
```bash
ros2 launch ex_5_2_moveit_servo servo.launch.py teleoperar:=false
ros2 service call /servo_node/switch_command_type moveit_msgs/srv/ServoCommandType "{command_type: 1}"
ros2 topic pub -s -r 50 /servo_node/delta_twist_cmds geometry_msgs/msg/TwistStamped \
    "{header: {stamp: now, frame_id: panda_link0}, twist: {linear: {x: 0.05}}}"
```
La pinza avanza en x a 5 cm/s mientras corre `ros2 topic pub`, y se para 0.2 s después de cortarlo con Ctrl+C. El sello es obligatorio: Servo descarta todo mando cuyo `header.stamp` tenga más de `incoming_command_timeout` (0.2 s) de antigüedad. Por eso se pone `stamp: now`, y con `-s` ese «ahora» es el tiempo simulado de `/clock`, el mismo reloj que usa Servo.

Para teclado está `servo_keyboard_input`, de las demos de Servo. También necesita el reloj simulado:
```bash
ros2 run moveit_servo servo_keyboard_input --ros-args -p use_sim_time:=true
```

## Salida esperada
Reproducción de `/joint_states` de una ejecución real:

![servo](img/servo.gif)

```
[teleoperar]: TCP inicial (0.307, 0.0, 0.484); tablero a z = 0.2
[teleoperar]: adelante             vx pedida +0.060  medida +0.060 m/s (error 0.3 %)  estados [0]
[teleoperar]: derecha              vy pedida -0.060  medida -0.058 m/s (error 3.7 %)  estados [0]
[teleoperar]: izquierda            vy pedida +0.060  medida +0.056 m/s (error 6.8 %)  estados [0]
[teleoperar]: bajar hacia la mesa  TCP mínimo z = 0.214 m (14.1 mm sobre el tablero)  estados [0, 4]
[teleoperar]: subir                sube 0.0 mm de 180 pedidos  estados [4]
[teleoperar]: Códigos: 0 sin avisos, 4 frenando por colisión, 5 parada por colisión
```
- **Bajar.** Se piden 0.6 m de bajada (10 s a 6 cm/s) con solo 0.28 m de altura. Servo empieza a frenar a 3 cm de la colisión (`scene_collision_proximity_threshold`) y el TCP se queda a 14 mm del tablero: lo que sobresalen los dedos del modelo de colisión, más el margen.
- **Subir no funciona.** Es la limitación de Servo que se explica en *Cómo funciona por dentro*: tan cerca de la mesa, la escala de velocidad es ~0.001 *en cualquier dirección*.

## Estructura del ejemplo
```
ex_5_2_moveit_servo/
├── package.xml  setup.py  setup.cfg  resource/
├── img/servo.gif
├── config/servo_panda.yaml          # parámetros de Servo
├── ex_5_2_moveit_servo/
│   ├── perfil.py                    # fases de velocidad y utilidades (sin ROS)
│   └── teleoperar.py                # nodo: mesa en la escena, modo TWIST, twists a 100 Hz, informe
├── launch/servo.launch.py
└── test/
    ├── test_unit_perfil.py
    └── test_servo_launch.py
```

## Recorrido por los componentes

### `config/servo_panda.yaml`
Basado en `panda_simulated_config.yaml` de `moveit_servo` (BSD-3). Va bajo la clave `moveit_servo:`, que es donde lo busca `servo_node`.

| Parámetro | Valor | Significado |
|---|---|---|
| `move_group_name` | `panda_arm` | Grupo del SRDF que se mueve |
| `publish_period` | 0.01 | Mandos a 100 Hz |
| `incoming_command_timeout` | 0.2 | Sin twist durante 0.2 s → se para (como soltar el joystick) |
| `command_in_type` | `speed_units` | Twist en m/s y rad/s (`unitless` sería [−1, 1] escalado) |
| `command_out_type` / `command_out_topic` | `trajectory_msgs/JointTrajectory` en `/panda_arm_controller/joint_trajectory` | El JTC del 5.1 acepta trayectorias por topic además de por acción |
| `use_smoothing` + `AccelerationLimitedPlugin` | — | Limita la aceleración de los mandos: por eso al cambiar de sentido tarda más de 1 s en alcanzar la velocidad |
| `lower_singularity_threshold` / `hard_stop_singularity_threshold` | 17 / 30 | Número de condición del jacobiano a partir del cual frena / se para. Son los valores por defecto de Servo; con 10, el de la demo, frenaba en los tramos laterales |
| `joint_limit_margins` | 0.12 rad | Se para a esa distancia de un límite articular |
| `check_collisions`, `collision_check_rate` | true, 20 Hz | Comprueba colisiones con su propia escena de planificación |
| `scene_collision_proximity_threshold` | 0.03 m | Empieza a frenar a 3 cm de la escena |
| `is_primary_planning_scene_monitor` | true | No hay `move_group`: la escena de Servo es la principal |

### `ex_5_2_moveit_servo/perfil.py` (sin ROS)
| Elemento | Descripción |
|---|---|
| `Fase(nombre, duracion, velocidad)` | Velocidad lineal constante del TCP en `panda_link0` |
| `PERFIL` | adelante (+x, 3 s), derecha (−y, 2.5 s), izquierda (+y, 2.5 s), bajar (−z, 10 s), subir (+z, 3 s) |
| `fase_en(t)` | Fase activa en el instante t, o `None` al terminar |
| `velocidad_media(muestras)` | (p_fin − p_ini)/(t_fin − t_ini) |

La fase *adelante* aleja la mano de la base. Desde `ready`, a x = 0.31 m, bajar hace que `panda_joint4` llegue a su límite antes que la mano a la mesa, y Servo se para por `JOINT_BOUND` (código 6).

### `ex_5_2_moveit_servo/teleoperar.py`
| Paso | Cómo |
|---|---|
| Mesa en la escena de Servo | `CollisionObject` (caja, mismas medidas que en el MJCF del 5.1) publicado en `/collision_object`. El `PlanningSceneMonitor` de Servo escucha ahí (`startWorldGeometryMonitor`) |
| Modo twist | Servicio `/servo_node/switch_command_type` (`moveit_msgs/srv/ServoCommandType`, `TWIST = 1`) |
| Mandos | `TwistStamped` en `/servo_node/delta_twist_cmds`, `frame_id = panda_link0`, cada 10 ms |
| Medida del TCP | TF `panda_link0 → panda_hand` (de `robot_state_publisher`) menos 10.34 cm en z. El instante es el **sello del TF** (tiempo simulado), porque Servo trabaja con `use_sim_time` |
| Estados | `/servo_node/status` (`moveit_msgs/msg/ServoStatus`): códigos de cada fase |
| Criterios | Error de velocidad en el plano < 20 % en el último segundo de cada fase (en régimen). En *bajar*: TCP mínimo > tablero y aviso de colisión (código 4 o 5) |

### `launch/servo.launch.py`
| Elemento | Descripción |
|---|---|
| `MoveItConfigsBuilder(...)` | URDF del 5.1 (`ex_5_1_moveit_pick_place/urdf/panda_mujoco.urdf.xacro`), SRDF y `hard_joint_limits.yaml` de `panda_moveit_config` (límites de aceleración para el filtro) |
| `static_transform_publisher`, `robot_state_publisher`, `ros2_control_node`, `spawner` | Como en el 5.1, pero solo con `joint_state_broadcaster` y `panda_arm_controller` |
| `servo_node` (`moveit_servo`) | Parámetros de `servo_panda.yaml`, más `update_period` y `planning_group_name` del filtro de aceleración, más el modelo del robot |
| `rviz2` | `demo_rviz_config_ros.rviz` de `moveit_servo` |
| `teleoperar` | A los 6 s, si `teleoperar:=true` |

## Cómo funciona por dentro
```mermaid
flowchart LR
    TW["twist (m/s)"] --> IK
    subgraph SN["servo_node"]
        direction TB
        IK["Δq = J⁺(q) · v · dt"] --> SG["× escala_singularidad(cond(J))<br>de 1 a 0 entre 17 y 30"]
        SG --> CL["× escala_colisión(d)<br>e^(k(d − 0.03)) por debajo de 3 cm<br>0.001 en d = 0"]
        CL --> LIM["límites articulares<br>(margen 0.12 rad): parada"]
        LIM --> FA["filtro de aceleración"]
    end
    FA -->|"JointTrajectory (100 Hz, topic)"| JTC["JTC"]
    JTC --> MJ["MuJoCo"]
```
- **Sin `move_group`.** Servo carga el modelo del robot y tiene su propio `PlanningSceneMonitor`: estado desde `/joint_states` y objetos desde `/collision_object`. No planifica: integra velocidades.
- **La escala de colisión no mira la dirección.** `CollisionMonitor` calcula la distancia mínima del robot a la escena y multiplica **todo** el mando por e^{k(d − umbral)}. Pegado a la mesa, alejarse también va al 0.1 %: la fase *subir* no sube.
  - En un sistema real hay que salir con otra estrategia: mando articular, `pause_servo` y un plan de MoveIt, o un umbral menor.
  - Es una decisión de diseño de Servo (prudente: no sabe qué hará el operador), no un fallo del ejemplo.
- **Dos relojes.** Servo y `ros2_control` usan el reloj simulado de MuJoCo. Si la simulación va más lenta que el tiempo real, una velocidad medida con el reloj de pared sale menor: en este ejemplo, un 26 % menor antes de corregirlo.

## Tests
```bash
colcon test --base-paths src/mujoco_tutorial --packages-select ex_5_2_moveit_servo
colcon test-result --test-result-base build/ex_5_2_moveit_servo --verbose
```
| Test | Qué verifica |
|---|---|
| `test_unit_perfil.py` | Orden y fin de las fases. La bajada pide > 0.38 m (más que la altura disponible). El tramo lateral vuelve a y = 0. Velocidad media exacta en muestras sintéticas |
| `test_servo_launch.py` (headless, ~30 s) | `teleoperar` termina con 0: seguimiento ±20 %, TCP sobre el tablero y aviso de colisión. Además, medido por el test: `/servo_node/status` publica el código 4 o 5, y por TF el TCP baja de 0.25 m pero nunca de 0.2 m |

## Problemas frecuentes
| Síntoma | Causa y solución |
|---|---|
| El robot no se mueve y el estado es `JOINT_BOUND` (6) | Cerca de un límite articular. Desde `ready`, bajar la mano lleva `panda_joint4` al límite: alejar antes la mano de la base |
| Avisos continuos `Moving closer to a singularity, decelerating` | Umbral de singularidad bajo: `lower_singularity_threshold` 17 (por defecto) en vez de 10 |
| Tras acercarse a un obstáculo, Servo no obedece en ninguna dirección | La escala de colisión no depende de la dirección (ver arriba). Salir con mando articular o desactivar temporalmente `check_collisions` |
| `ros2 topic pub` publica pero el robot no se mueve | Mando sin sello (sello 0) o sellado con reloj de pared: Servo lo descarta por viejo. Usa `-s` y `stamp: now` ([FAQ #41](../../docs/FAQ.md)) |
| La velocidad medida es menor que la pedida | Medir con tiempo simulado (sellos) y en régimen: el filtro de aceleración tarda en alcanzarla |
| `Servo no acepta el modo TWIST` | `servo_node` aún no está listo: el nodo espera al servicio, pero comprueba que `moveit_servo` está compilado y en el entorno |

## Para saber más
- [Tutorial de MoveIt Servo](https://moveit.picknik.ai/main/doc/examples/realtime_servo/realtime_servo_tutorial.html) y el `README.md`/`MIGRATION.md` de `moveit_servo`.
- `moveit_servo/src/collision_monitor.cpp`: la escala exponencial por proximidad.
- Ejemplo [2.4](../../seccion_2_robotica/ex_2_4_espacio_operacional/): control en espacio operacional sin ROS, la misma idea a nivel de pares.
