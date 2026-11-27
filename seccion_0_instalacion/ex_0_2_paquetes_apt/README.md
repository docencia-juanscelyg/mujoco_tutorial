[← Volver a la Sección 0 – Instalación](../README.md)

# Ejemplo 0.2 – Paquetes apt: mujoco_vendor y mujoco_ros2_control

> **Tipo de ejemplo:** paquete colcon `ament_python` que usa ROS 2.

Este ejemplo pone en marcha las demos oficiales de `mujoco_ros2_control` instaladas por apt, con ventana y sin ella (**headless**). También muestra cómo hablar con el robot simulado desde un nodo propio, usando solo topics.

## Qué aprenderás
- Qué instala cada paquete apt de MuJoCo para ROS 2.
- Que en `mujoco_ros2_control` **no hay un «nodo de MuJoCo»**: el simulador corre dentro de `ros2_control_node` y hace de *hardware* de ros2_control.
- A incluir el launch de otro paquete y pasarle argumentos (`headless`).
- A mandar posiciones a un controlador (`/position_controller/commands`) y leer el estado (`/joint_states`).
- A medir la frecuencia de un topic con `header.stamp` en **tiempo de simulación**.

## Requisitos previos
- [Ejemplo 0.1](../ex_0_1_requisitos/) en verde.
- Paquetes apt (requiere `sudo`):
  ```bash
  sudo apt install ros-rolling-mujoco-vendor ros-rolling-mujoco-ros2-control \
                   ros-rolling-mujoco-ros2-control-demos
  ```

| Paquete apt | Qué contiene |
|---|---|
| `ros-rolling-mujoco-vendor` | La librería C de MuJoCo y sus cabeceras, en `/opt/ros/rolling/opt/mujoco_vendor/`. Desde CMake se enlaza como `mujoco::mujoco` |
| `ros-rolling-mujoco-ros2-control` | El plugin de hardware `MujocoSystemInterface` y el ejecutable que arranca la simulación dentro de ros2_control |
| `ros-rolling-mujoco-ros2-control-demos` | Robots de ejemplo (MJCF + URDF + controladores) y sus launch `01_basic_robot`, `03_pid_control`… |

## Compilarlo
```bash
cd ~/mujoco_tutorial
source /opt/ros/rolling/setup.bash && source .venv/bin/activate
colcon build --packages-select ex_0_2_paquetes_apt
source install/setup.bash
```

## Ejecutarlo

**1. Robot básico con visor** (terminal 1):
```bash
ros2 launch ex_0_2_paquetes_apt robot_basico.launch.py
```
**2. Moverlo** (terminal 2):
```bash
ros2 run ex_0_2_paquetes_apt mover_brazo --q1 0.5 --q2 -0.5
```
**3. Demo PID sin ventana y verificación** (cierra lo anterior primero):
```bash
ros2 launch ex_0_2_paquetes_apt pid_headless.launch.py          # terminal 1
ros2 run ex_0_2_paquetes_apt verificar_joint_states --duracion 3  # terminal 2
```

## Salida esperada
Así se ve `robot_basico.launch.py` mientras `mover_brazo` manda `[0.5, −0.5]` rad. Tras un segundo quieto, `joint1` y `joint2` alcanzan el objetivo:

![mover_brazo](img/mover_brazo.gif)


- En el log del launch headless aparece `Running in HEADLESS mode`.
- `mover_brazo`:
  ```
  [INFO] [mover_brazo]: objetivo alcanzado en 1.43 s (error 0.0472 rad)
  ```
- `verificar_joint_states`:
  ```
  OK frecuencia=50.0 Hz articulaciones=['joint1', 'joint2']
  ```
- `ros2 topic hz /joint_states` → unos 50 Hz.

## Estructura del ejemplo
```
ex_0_2_paquetes_apt/
├── package.xml                     # dependencias ROS del paquete
├── setup.py  setup.cfg             # instalación ament_python y ejecutables
├── resource/ex_0_2_paquetes_apt    # marcador del índice de paquetes (vacío)
├── img/mover_brazo.gif            # salida esperada (README)
├── launch/
│   ├── robot_basico.launch.py      # incluye 01_basic_robot (argumento headless)
│   └── pid_headless.launch.py      # incluye 03_pid_control con headless:=true
├── ex_0_2_paquetes_apt/            # módulo Python
│   ├── utilidades.py               # funciones puras: frecuencia, error, stamps
│   ├── mover_brazo.py              # nodo: manda un objetivo hasta alcanzarlo
│   └── verificar_joint_states.py   # nodo: comprueba frecuencia y articulaciones
└── test/
    ├── test_unit_utilidades.py     # utilidades sin ROS
    ├── test_unit_verificar.py      # evaluar() con tiempos sintéticos
    ├── test_robot_basico_launch.py # launch_testing de robot_basico (headless)
    └── test_pid_headless_launch.py # launch_testing de pid_headless + verificador
```

## Recorrido por los componentes

### `launch/robot_basico.launch.py`
No arranca nodos propios: **incluye** el launch `01_basic_robot.launch.py` de `mujoco_ros2_control_demos`.

| Elemento | Para qué sirve |
|---|---|
| `DeclareLaunchArgument("headless", default_value="false")` | Declara el argumento en este launch, para poder escribir `headless:=true` en la línea de órdenes |
| `FindPackageShare("mujoco_ros2_control_demos")` | Resuelve la carpeta `share/` del paquete, esté en `/opt/ros/rolling` o en el workspace |
| `PathJoinSubstitution([...])` | Construye la ruta al launch incluido en tiempo de lanzamiento |
| `IncludeLaunchDescription(..., launch_arguments=...)` | Ejecuta el otro launch y le reenvía `headless` con `LaunchConfiguration("headless")` |

### `launch/pid_headless.launch.py`
Tiene la misma estructura, pero incluye `03_pid_control.launch.py` con `headless` fijado a `"true"`. En esa demo el robot tiene actuadores `motor` (par) en el MJCF, y un PID de ros2_control convierte el mando de posición en par. Así se manda en posición un robot que en realidad está controlado en esfuerzo.

### `ex_0_2_paquetes_apt/utilidades.py`
Funciones **sin ROS**, para poder probarlas sin arrancar nada:

| Función | Descripción |
|---|---|
| `frecuencia_media(tiempos)` | `(N − 1) / (t_N − t_1)` en Hz. Devuelve `0.0` con menos de dos muestras |
| `stamp_a_segundos(stamp)` | `builtin_interfaces/msg/Time` → `sec + nanosec·1e-9` |
| `error_maximo(nombres, posiciones, objetivo)` | Máximo de `|q − q_obj|`. Empareja por **nombre**, porque el orden de `JointState.name` no está garantizado |

### `ex_0_2_paquetes_apt/mover_brazo.py`
| Elemento | Descripción |
|---|---|
| `class MoverBrazo(Node)` | Publicador en `/position_controller/commands` (`std_msgs/msg/Float64MultiArray`) y suscriptor de `/joint_states` (`sensor_msgs/msg/JointState`) |
| `mandar()` | Publica `[q1, q2]`, en el orden de articulaciones configurado en el controlador |
| `error()` | Error máximo con el último estado, o `None` si aún no ha llegado ninguno |
| `main()` | Bucle `spin_once` + `mandar()` hasta que el error baja de `--tolerancia` (0.05 rad) o vence `--timeout` (20 s). Devuelve 0 o 1 |

El mando **se repite en cada vuelta** a propósito. Si el nodo arranca antes de que el controlador esté activo, un único mensaje se perdería.

### `ex_0_2_paquetes_apt/verificar_joint_states.py`
| Elemento | Descripción |
|---|---|
| `class Verificador(Node)` | Se suscribe a `/joint_states` con cola 50 y acumula `header.stamp` y nombres |
| `evaluar(tiempos, nombres)` | Función pura que comprueba, en este orden, que hay muestras, que están `joint1` y `joint2` y que la frecuencia está en [45, 55] Hz. Devuelve `(ok, línea)` |
| `main()` | Escucha `--duracion` s, imprime la línea `OK …` o `FALLO …` y sale con 0 o 1 |

### `package.xml`, `setup.py`, `setup.cfg`, `resource/`
- `package.xml`: incluye `exec_depend` de `mujoco_ros2_control_demos`. Así `rosdep` instala las demos y `colcon test` las encuentra en el entorno.
- `setup.py`:
  - `entry_points` crea los ejecutables `mover_brazo` y `verificar_joint_states`.
  - `data_files` instala los launch y el README en `share/`.
- `setup.cfg`: coloca los ejecutables en `lib/<paquete>/`, que es donde los busca `ros2 run`.
- `resource/ex_0_2_paquetes_apt`: fichero vacío que registra el paquete en el índice de ament.

## Cómo funciona por dentro
```mermaid
flowchart LR
    CMD["/position_controller/commands"] --> PC
    subgraph NODO["ros2_control_node (proceso de mujoco_ros2_control)"]
        CM["controller_manager"]
        PC["position_controller"]
        JSB["joint_state_broadcaster"]
        HW["MujocoSystemInterface"]
        MJ["MuJoCo (física)"]
        CM --- PC
        CM --- JSB
        PC -->|"mandos"| HW
        HW -->|"mj_step"| MJ
        HW -->|"estados"| JSB
    end
    JSB --> JS["/joint_states (50 Hz)"]
    MJ --> CLK["/clock"]
    CLK --> UST["use_sim_time en todos los nodos"]
```
- Las demos publican `/clock` y activan `use_sim_time`. Por eso `header.stamp` es tiempo de simulación: aunque el PC vaya lento, los mensajes salen cada 0.02 s **simulados**.
- En `headless`, `mujoco_ros2_control` no crea la ventana, pero sigue simulando a la misma velocidad.

## Tests
```bash
colcon test --packages-select ex_0_2_paquetes_apt
colcon test-result --test-result-base build/ex_0_2_paquetes_apt --verbose
```
| Test | Qué verifica |
|---|---|
| `test_unit_utilidades.py` | `frecuencia_media` y `error_maximo` con números conocidos |
| `test_unit_verificar.py` | `evaluar()` con 50 Hz (OK), 10 Hz (FALLO) y una articulación ausente |
| `test_robot_basico_launch.py` | Arranca `robot_basico` en headless. Comprueba que `/joint_states` llega en < 30 s, a 45–55 Hz, con `joint1`/`joint2`, y que el error tras mandar `[0.5, −0.5]` baja de 0.05 rad en < 10 s |
| `test_pid_headless_launch.py` | Lo mismo con la demo PID, más `ros2 run … verificar_joint_states`, que debe imprimir `OK frecuencia=` |

Los launch tests usan `ROS_DOMAIN_ID` 41 y 42 y `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, para no interferir con otros robots ni entre sí.

## Problemas frecuentes

### Avisos normales en el log (no son errores)
- `rmem_max ... lower than the recommended minimum` (CycloneDDS). Ver [FAQ](../../docs/FAQ.md).
- `Could not enable FIFO RT scheduling policy`: no hay permisos de tiempo real. Es irrelevante en simulación.
- `OpenGL error 0x502 in or before mjr_makeContext` en headless: el contexto offscreen se crea igualmente.

## Para saber más
- [ros-controls/mujoco_ros2_control](https://github.com/ros-controls/mujoco_ros2_control): carpeta `mujoco_ros2_control_demos/` (launch, MJCF y `config/controllers.yaml`).
- [pal-robotics/mujoco_vendor](https://github.com/pal-robotics/mujoco_vendor).
- [Documentación de ros2_control](https://control.ros.org/rolling/).
