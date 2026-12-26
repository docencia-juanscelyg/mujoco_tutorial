[← Volver a la Sección 5 – Ecosistema ROS sobre MuJoCo](../README.md)

# Ejemplo 5.1 – MoveIt 2 sobre MuJoCo: pick & place con el Panda

> **Tipo de ejemplo:** paquete colcon `ament_cmake` con un nodo C++ (MoveGroupInterface).

El Panda de MuJoCo Menagerie, simulado con `mujoco_ros2_control`, coge un cubo de una mesa y lo deja en otra posición. Toda la planificación la hace **MoveIt 2**:
- OMPL para los tramos libres;
- trayectorias cartesianas para bajar y subir;
- escena de colisión con la mesa y el cubo, que se adjunta a la mano al cogerlo.

La física la pone MuJoCo: el cubo se sujeta por rozamiento entre los dedos. Si el agarre fallara, el cubo se caería.

La configuración de MoveIt es la estándar del Panda (`moveit_resources_panda_moveit_config`). Solo cambia el `robot_description`, que lleva el hardware de MuJoCo en vez del simulado `mock_components`.

## Qué aprenderás
- A conectar un robot de Menagerie con su URDF de ROS. Las joints del MJCF deben llamarse como las del URDF; se adapta el modelo con `MjSpec` al compilar.
- A lanzar `move_group` con `MoveItConfigsBuilder` reutilizando la configuración de otro paquete.
- `MoveGroupInterface` en C++:
  - objetivos con nombre y objetivos de pose;
  - `plan`/`execute`;
  - `computeCartesianPath`;
  - `attachObject`/`detachObject`.
- `PlanningSceneInterface`: objetos de colisión a partir de la pose **medida** en el simulador.
- A leer el estado de objetos libres de MuJoCo con el plugin `FreeJointStatePublisher` de `mujoco_ros2_control`.
- A generar un MJCF en tiempo de compilación desde CMake con el Python del venv.

## Requisitos previos
- Ejemplos [4.1](../../seccion_4_ros2_control/ex_4_1_urdf_a_mjcf/) (`mujoco_ros2_control` y JTC) y [4.4](../../seccion_4_ros2_control/ex_4_4_plugin_fuerza/) (plugins de `mujoco_ros2_control`). Para `MjSpec`, el [1.5](../../seccion_1_fundamentos/ex_1_5_mjspec/).
- MoveIt 2 por apt (`ros-rolling-moveit`).
- `moveit_resources_panda_description` y `moveit_resources_panda_moveit_config` por apt (`ros-rolling-moveit-resources-panda-description` y `ros-rolling-moveit-resources-panda-moveit-config`, versión en [versions.yaml](../../versions.yaml), `ros_apt.moveit_resources_panda`). Los instala `rosdep install`.
- `mujoco_ros2_control` desde fuente ([0.5](../../seccion_0_instalacion/ex_0_5_ros2_control_fuente/)).
- El Panda de `mujoco-menagerie` en caché del venv (se descarga la primera vez, como en el [2.2](../../seccion_2_robotica/ex_2_2_cinematica_inversa/)).

## Compilarlo
Con el venv activado: CMake lo usa para generar el MJCF con `mujoco`.
```bash
cd ~/mujoco_tutorial
source /opt/ros/rolling/setup.bash && source .venv/bin/activate
colcon build --base-paths src/mujoco_tutorial --packages-select ex_5_1_moveit_pick_place
source install/setup.bash
```

## Ejecutarlo
```bash
ros2 launch ex_5_1_moveit_pick_place pick_place.launch.py                         # visor MuJoCo + RViz + tarea
ros2 launch ex_5_1_moveit_pick_place pick_place.launch.py headless:=true rviz:=false
ros2 launch ex_5_1_moveit_pick_place pick_place.launch.py tarea:=false            # solo MoveIt: planificar desde RViz
```
El nodo `pick_place` arranca 8 s después que el resto. Con `tarea:=false` se puede mover el brazo con el panel *MotionPlanning* de RViz: los planes se ejecutan en MuJoCo.

## Salida esperada
Reproducción de una ejecución real (`/joint_states` y `/estado_objetos` grabados y renderizados en el mismo MJCF):

![pick_place](img/pick_place.gif)

```
[pick_place]: Cubo en (0.500, -0.200, 0.220)
[pick_place]: Pinza → 0.040 m
[pick_place]: pre-agarre      OMPL: 21 puntos, 1.99 s
[pick_place]: agarre          cartesiana: 100 % del camino, 11 puntos
[pick_place]: Pinza → 0.000 m
[pick_place]: elevar          cartesiana: 100 % del camino, 12 puntos
[pick_place]: pre-colocación OMPL: 14 puntos, 1.24 s
[pick_place]: colocar         cartesiana: 100 % del camino, 11 puntos
[pick_place]: Pinza → 0.040 m
[pick_place]: retirada        cartesiana: 100 % del camino, 11 puntos
[pick_place]: Cubo final en (0.505, 0.199, 0.220): error al destino 5.6 mm, altura 0.0 mm sobre la inicial; tarea 14.2 s
```
- Al cerrar, la pinza se queda en 20 mm por dedo (`pinza=20 mm` en el GIF): el cubo de 40 mm frena los dedos. Es el agarre por fuerza: el actuador sigue empujando hacia 0, con un máximo de 40 N.
- El error de 5–6 mm sale sobre todo del pequeño giro y desplazamiento del cubo entre los dedos al cerrar.

## Estructura del ejemplo
```
ex_5_1_moveit_pick_place/
├── CMakeLists.txt  package.xml
├── img/pick_place.gif
├── scripts/generar_escena_panda.py       # MjSpec: Panda de Menagerie → nombres URDF + mesa + cubo (al compilar)
├── urdf/panda_mujoco.urdf.xacro          # URDF de panda_description + ros2_control con MuJoCo
├── config/controladores.yaml             # JTC del brazo, pinza, joint_state_broadcaster, plugin de objetos
├── config/moveit.rviz                    # RViz de panda_moveit_config (sin el panel de rviz_visual_tools)
├── include/ex_5_1_moveit_pick_place/plan_agarre.hpp
├── src/plan_agarre.cpp                   # geometría de la tarea (sin ROS)
├── src/pick_place.cpp                    # nodo: escena de colisión + secuencia con MoveGroupInterface
├── launch/pick_place.launch.py
└── test/
    ├── test_unit_plan_agarre.cpp
    └── test_pick_place.launch.py
```

## Recorrido por los componentes

### `scripts/generar_escena_panda.py` – el MJCF
`mujoco_ros2_control` asocia cada joint del bloque `ros2_control` con la joint del MJCF **del mismo nombre**, y cada actuador con la joint que mueve. El Panda de Menagerie usa `joint1..7`; el URDF que conoce MoveIt usa `panda_joint1..7`.

| Paso | Cómo |
|---|---|
| Cargar el Panda de Menagerie | `mujoco_menagerie.get("franka_emika_panda").path()` + `MjSpec.from_file`. `spec.meshdir` absoluto, porque el XML generado vive en `install/` |
| Renombrar joints y **sus referencias** | `j.name`, `a.target` y `e.name1`/`e.name2`. MjSpec enlaza por nombre: si solo se renombra la joint, la compilación falla con `unknown element 'finger_joint1' in equality constraint` |
| Pinza | Menagerie la mueve con un tendón y `ctrl` 0–255. Se borran actuador y tendón (`spec.delete`) y se añade un actuador de **posición** en `panda_finger_joint1` (`set_to_position(kp=1000, kv=50)`, 0–0.04 m, ±40 N). La igualdad de Menagerie mantiene `finger_joint2 = finger_joint1` |
| Contactos | `cone = elliptic` e `impratio = 10`, como `mjx_single_cube.xml` de Menagerie: el cubo desliza menos entre los dedos |
| Escena | Mesa (caja, tablero a z = 0.2), cubo libre `cubo` de 4 cm y 0.1 kg con `condim=4` (fricción torsional), y marca decorativa del destino con `contype=conaffinity=0` |
| Keyframe `listo` | Brazo en la pose `ready` del SRDF y pinza abierta. Lo aplica el hardware con `initial_keyframe` |

En `CMakeLists.txt`, `add_custom_command` lo ejecuta con `${Python3_EXECUTABLE}`. `FindPython3` toma el venv activo (`VIRTUAL_ENV`), que tiene `mujoco` y `mujoco-menagerie`. El resultado se instala en `share/ex_5_1_moveit_pick_place/mjcf/`.

### `urdf/panda_mujoco.urdf.xacro`
| Elemento | Descripción |
|---|---|
| `xacro:include .../panda.urdf.xacro` | El URDF de `moveit_resources_panda_description`: mismos links, joints y mallas que conoce MoveIt |
| `<hardware>` | `mujoco_ros2_control/MujocoSystemInterface` con `mujoco_model` (el MJCF generado), `headless` e `initial_keyframe=listo` |
| macro `articulacion` | Mando `position` y estados `position`/`velocity` para `panda_joint1..7` y `panda_finger_joint1` |
| `panda_finger_joint2` | No aparece. Es `mimic` en el URDF: lo calculan `robot_state_publisher` y MoveIt, y en MuJoCo lo arrastra la igualdad |

### `config/controladores.yaml`
| Controlador | Tipo | Uso |
|---|---|---|
| `panda_arm_controller` | `joint_trajectory_controller/JointTrajectoryController` | El que espera `moveit_controllers.yaml` de `panda_moveit_config`: acción `/panda_arm_controller/follow_joint_trajectory` |
| `panda_hand_controller` | `forward_command_controller/ForwardCommandController` (`position`) | Apertura de cada dedo en `/panda_hand_controller/commands`. En Rolling no hay `parallel_gripper_action_controller` por apt |
| `joint_state_broadcaster` | — | `/joint_states` |
| `mujoco_plugins.objetos` | `mujoco_ros2_control_plugins/FreeJointStatePublisherPlugin` | Pose del cuerpo libre `cubo` en `/estado_objetos` (`FreeJointStateArray`) a 20 Hz, en el marco del mundo de MuJoCo |

### `src/plan_agarre.cpp` – geometría (sin ROS)
| Función | Descripción |
|---|---|
| `orientacion_hacia_abajo(yaw)` | q = Rz(yaw)·Rx(π) = (cos(yaw/2), sin(yaw/2), 0, 0) en orden (x, y, z, w): el eje Z de la mano apunta a −Z del mundo |
| `mano_para_tcp(tcp, yaw)` | MoveIt planifica para `panda_hand`, pero la tarea se piensa en el TCP (entre las yemas). Con la mano hacia abajo, `panda_hand` queda `kTcpDesdeMano` = 10.34 cm por encima |
| `etapas_pick_place(cubo, destino, alturas)` | Seis etapas: pre-agarre (OMPL), agarre (recta), elevar (recta), pre-colocación (OMPL), colocar (recta, a 4 mm del tablero), retirada (recta) |

### `src/pick_place.cpp` – el nodo
| Paso | API de MoveIt / ROS |
|---|---|
| Nodo con `automatically_declare_parameters_from_overrides(true)` | `MoveGroupInterface` carga el modelo del robot en el propio proceso con `robot_description` y `robot_description_semantic`, que le pasa el launch |
| Executor en otro hilo | `MoveGroupInterface` necesita que el nodo se esté atendiendo: estado actual del robot y acciones de `move_group` |
| `esperar_cubo()` | Suscripción a `/estado_objetos`. La percepción la da el simulador |
| Escena de colisión | `PlanningSceneInterface::applyCollisionObjects` con dos `CollisionObject` tipo `BOX`: `mesa` y `cubo`, este en la pose medida |
| Configuración | `setEndEffectorLink("panda_hand")`, `setPoseReferenceFrame("panda_link0")`, `setPlanningTime(5)`, `setNumPlanningAttempts(5)`, escalado de velocidad y aceleración 0.4 |
| `ir_a_nombrada()` | `setNamedTarget("ready")` (group_state del SRDF) + `move()` |
| `planificar_y_ir()` | `setPoseTarget` + `plan` (OMPL en `move_group`) + `execute` |
| `ir_en_linea_recta()` | `computeCartesianPath({pose}, 0.005, trayectoria, false)`: pasos de 5 mm y **sin** comprobar colisiones, porque los dedos tienen que tocar el cubo. Exige ≥ 99 % del camino |
| Al agarrar | Pinza a 0, espera 1.5 s y `attachObject("cubo", "panda_hand", {dedos})`: desde ahí el cubo viaja con la mano en la escena de MoveIt y los dedos pueden tocarlo |
| Al soltar | Pinza a 0.04 y `detachObject("cubo")` |
| Resultado | Nueva lectura de `/estado_objetos`. Código 0 si el cubo está a < 2 cm del destino y a ± 5 mm de su altura inicial |

### `launch/pick_place.launch.py`
| Elemento | Descripción |
|---|---|
| `MoveItConfigsBuilder("moveit_resources_panda", package_name="moveit_resources_panda_moveit_config")` | SRDF, `kinematics.yaml` (KDL), `joint_limits.yaml`, OMPL y `moveit_controllers.yaml` de `panda_moveit_config`. `.robot_description(file_path=<nuestro xacro>)` sustituye el URDF |
| `static_transform_publisher world → panda_link0` | El SRDF tiene una virtual joint `world`, y `computeCartesianPath` transforma a ese marco. Sin el TF falla con `"world" passed to lookupTransform ... does not exist` |
| `robot_state_publisher`, `ros2_control_node` (MuJoCo), `spawner` | Como en la sección 4 |
| `move_group` | `moveit.to_dict()` + `use_sim_time` |
| `rviz2` | Con `moveit.rviz` y los parámetros que necesita el plugin MotionPlanning |
| `pick_place` | A los 8 s, con el modelo del robot como parámetros |

Todo va dentro de una `OpaqueFunction` porque el valor de `headless` hace falta como texto para las *mappings* de xacro.

## Cómo funciona por dentro
```mermaid
flowchart LR
    PP["pick_place (C++)"] -->|"MoveGroupInterface"| MG["move_group<br>OMPL / cartesiano"]
    MG -->|"FollowJointTrajectory"| JTC["panda_arm_controller<br>(JTC, 200 Hz)"]
    PP -->|"/panda_hand_controller/commands"| HC["panda_hand_controller"]
    JTC -->|"position"| HW["MujocoSystemInterface"]
    HC -->|"position"| HW
    HW -->|"ctrl"| ACT["actuadores de posición<br>del MJCF (Menagerie)"]
    ACT --> FIS["física: contactos dedo–cubo"]
    FIS -->|"qpos"| HW
    HW -->|"/joint_states"| MG
    FIS -->|"/estado_objetos<br>(FreeJointStatePublisher)"| PP
```
- **Dos modelos del mismo robot.** MoveIt usa el URDF (colisiones con mallas de `panda_description`) y MuJoCo el MJCF de Menagerie. Coinciden en cinemática y nombres de joints, que es lo único que las une. La escena de colisión de MoveIt (mesa, cubo) es aparte: aquí se construye con la pose medida en MuJoCo.
- **Agarre por fuerza.** El controlador manda "cerrar a 0". El actuador de posición (kp = 1000 N/m) empuja con kp·0.02 = 20 N por dedo contra el cubo. El rozamiento (μ = 1, cono elíptico) sostiene 0.1 kg con margen.
- **Limitador de Rolling.** `ros2_control` limita cada mando según los `<limit>` del URDF. Por eso aparecen mensajes `Command of at least one joint is out of limits ... limited`: la pinza baja a la velocidad máxima del URDF y el JTC se recorta unas milésimas.

## Tests
```bash
colcon test --base-paths src/mujoco_tutorial --packages-select ex_5_1_moveit_pick_place
colcon test-result --test-result-base build/ex_5_1_moveit_pick_place --verbose
```
| Test | Qué verifica |
|---|---|
| `test_unit_plan_agarre` (gtest) | Cuaternión unitario con el eje Z de la mano = (0, 0, −1) para cualquier yaw. El TCP queda en el punto pedido (< 1e-12 m). Seis etapas: agarre con el TCP en el centro del cubo, colocar a 4 mm del tablero, tramos rectos verticales |
| `test_pick_place.launch.py` (headless, ~30 s) | Solo con topics de `mujoco_ros2_control`. El cubo sube > 10 cm (agarre real). Acaba a < 2 cm de (0.5, 0.2) y a ± 5 mm de su altura inicial. Se mueve < 1 mm en el último segundo. El brazo vuelve a `ready` (< 0.02 rad por joint) |

## Problemas frecuentes
| Síntoma | Causa y solución |
|---|---|
| `unknown element 'finger_joint1' in equality constraint` al generar el MJCF | Al renombrar joints con MjSpec hay que renombrar también las referencias (actuadores, igualdades) |
| `No module named 'mujoco'` al compilar | Compilar con el venv activado: `FindPython3` debe encontrar `.venv/bin/python3` |
| `"world" passed to lookupTransform argument source_frame does not exist` | Falta el TF estático `world → panda_link0` |
| El cubo se escurre al subir | Fuerza o rozamiento insuficientes: subir `FUERZA_PINZA`/`KP_PINZA` en el generador o mantener `cone=elliptic` e `impratio` alto |
| `Command of at least one joint is out of limits` | Aviso del limitador de `ros2_control` en Rolling; no impide la tarea (ver [4.2](../../seccion_4_ros2_control/ex_4_2_interfaces_mando/)) |
| `No 3D sensor plugin(s) defined for octomap updates` | Aviso de `move_group`: no hay sensores 3D configurados (no hacen falta aquí) |
| `move_group` tarda en cerrarse con Ctrl+C | Normal: `launch` lo termina con SIGTERM a los 5 s |

## Para saber más
- [Tutoriales de MoveIt 2](https://moveit.picknik.ai/main/doc/tutorials/tutorials.html): *Your First C++ MoveIt Project*, *Planning Around Objects*, *Pick and Place with MoveIt Task Constructor*.
- [mujoco_ros2_control](https://github.com/ros-controls/mujoco_ros2_control): plugins (`FreeJointStatePublisher`, `ExternalWrench`, cámaras, lidar).
- [MuJoCo Menagerie – Franka Emika Panda](https://github.com/google-deepmind/mujoco_menagerie/tree/main/franka_emika_panda) (Apache 2.0).
- Ejemplo [5.2](../ex_5_2_moveit_servo/): el mismo Panda teleoperado con MoveIt Servo.
