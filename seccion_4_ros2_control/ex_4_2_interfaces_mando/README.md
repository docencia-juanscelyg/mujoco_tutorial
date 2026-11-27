[← Volver a la Sección 4 – ros2_control a fondo](../README.md)

# Ejemplo 4.2 – Actuadores de MuJoCo e interfaces de mando: cambio en caliente

> **Tipo de ejemplo:** paquete colcon `ament_cmake` con un nodo C++, sobre `mujoco_ros2_control`.

Un mismo robot puede mandarse en posición o en esfuerzo según la tarea. Ejemplos: posición para moverse y esfuerzo para contactos y control de impedancia (4.3). En `mujoco_ros2_control` el tipo de actuador del MJCF es fijo, pero la **interfaz de mando activa** se puede cambiar en ejecución.

Este ejemplo usa actuadores `motor` y dos controladores sobre las mismas joints, uno por interfaz. Un nodo C++ cambia de uno a otro con el servicio `switch_controller`:
1. **Posición**: el brazo va a (0.6, −0.8).
2. **Esfuerzo con par cero**: el brazo cae.
3. **Posición** otra vez: recupera el objetivo.

## Qué aprenderás
- La tabla de compatibilidades entre actuadores de MuJoCo e interfaces de ros2_control, y por qué hace falta `motor` para tener `effort`.
- El PID interno de `MujocoSystemInterface` (`pids_config_file`) para mandar en posición con un actuador `motor`, y cómo elegir sus ganancias para que sea estable.
- Controladores que compiten por las mismas joints y el cambio atómico con `controller_manager_msgs/srv/SwitchController` (`STRICT`).
- A cargar un controlador sin activarlo (`spawner --inactive`).

## Requisitos previos
[Ejemplo 4.1](../ex_4_1_urdf_a_mjcf/) (mujoco_ros2_control, controladores, launch).

## Compilarlo
```bash
cd ~/mujoco_tutorial
source /opt/ros/rolling/setup.bash && source .venv/bin/activate
colcon build --base-paths src/mujoco_tutorial --packages-select ex_4_2_interfaces_mando
source install/setup.bash
```

## Ejecutarlo
```bash
ros2 launch ex_4_2_interfaces_mando brazo.launch.py              # con visor
# otra terminal:
ros2 run ex_4_2_interfaces_mando cambiar_modo
# o a mano:
ros2 control list_controllers
ros2 control switch_controllers --activate control_esfuerzo --deactivate control_posicion
ros2 topic pub -r 50 /control_esfuerzo/commands std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0]}"
```

## Salida esperada
Posición, cambio a esfuerzo con par cero (cae) y vuelta a posición, reproducido desde el `/joint_states` real:

![cambiar_modo](img/cambiar_modo.gif)

```
[cambiar_modo]: 1. posición: q=(0.600, -0.801) error=0.0009 rad
[cambiar_modo]: 2. esfuerzo (par 0): cambio en 0.006 s, el hombro cae 3.461 rad en 1 s
[cambiar_modo]: 3. posición otra vez: cambio en 0.006 s, error=0.0032 rad
[cambiar_modo]: OK
```
- El cambio de controlador tarda unos milisegundos.
- Con par cero el brazo cae libremente hasta el límite de la joint (−3 rad).
- La integral del PID elimina el error por gravedad que tenía el 4.1.

En el log del `controller_manager` aparecerá `Command of at least one joint is out of limits`. Rolling aplica los límites del URDF (velocidad 5 rad/s) y recorta los mandos de posición que piden un salto mayor. Es lo esperado al mandar un escalón.

## Estructura del ejemplo
```
ex_4_2_interfaces_mando/
├── CMakeLists.txt  package.xml
├── img/cambiar_modo.gif
├── urdf/brazo.urdf.xacro       # el del 4.1 + interfaz effort + pids_config_file
├── mjcf/
│   ├── brazo_motores.xml       # misma geometría que el 4.1, actuadores <motor>
│   └── escena.xml
├── config/
│   ├── pid.yaml                # ganancias del PID de posición del plugin
│   └── controladores.yaml      # control_posicion y control_esfuerzo
├── launch/brazo.launch.py      # control_esfuerzo arranca --inactive
├── src/cambiar_modo.cpp
└── test/test_cambiar_modo.launch.py
```

## Recorrido por los componentes

### `urdf/brazo.urdf.xacro`
Es el del 4.1 con dos cambios:
- cada joint declara `<command_interface name="position"/>` **y** `<command_interface name="effort"/>`;
- el hardware recibe `<param name="pids_config_file">…/config/pid.yaml</param>`.

### `mjcf/brazo_motores.xml`
Tiene la geometría y las inercias que generó el conversor en el 4.1, pero con `<motor name="hombro" joint="hombro" ctrlrange="-200 200"/>`. El nombre coincide con la joint: así lo asocia el plugin y así se indexan las ganancias del PID.

| Interfaz de mando | MuJoCo `position` | `motor` |
|---|---|---|
| `position` | nativa | **con PID** (`pid.yaml`) |
| `effort` | no admitida | **nativa** |

### `config/pid.yaml`
`pid_gains.position.<joint>: {p, i, d, u_clamp_max/min, i_clamp_max/min}`. El PID corre **a la frecuencia del controller_manager** (200 Hz, dt = 5 ms), no a la de la física.

| Joint | p, i, d | Inercia vista | ωn = √(p/I) | dt·d/I |
|---|---|---|---|---|
| hombro | 200, 150, 15 | ≈ 0.66 kg·m² | 17 rad/s | 0.11 |
| codo | 60, 40, 3 | ≈ 0.06 kg·m² | 32 rad/s | 0.25 |

La primera versión usaba d = 25 en el codo (dt·d/I ≈ 2): el lazo oscilaba a ±30 rad/s con el par saturado. Un PID discreto exige dt·d/I ≪ 2.

### `config/controladores.yaml`
| Controlador | Tipo | `interface_name` |
|---|---|---|
| `control_posicion` | `forward_command_controller/ForwardCommandController` | `position` |
| `control_esfuerzo` | ídem | `effort` |

Los dos reclaman `[hombro, codo]`, así que solo uno puede estar activo.

### `launch/brazo.launch.py`
Es el del 4.1, pero el segundo spawner lleva `--inactive`: carga y configura `control_esfuerzo` sin activarlo.

### `src/cambiar_modo.cpp`
| Elemento | Descripción |
|---|---|
| `mantener(pub, mando, s, ex)` | Publica el mando durante s segundos atendiendo callbacks con un `SingleThreadedExecutor` |
| `cambiar(activar, desactivar, ex)` | `SwitchController` con `activate_controllers`, `deactivate_controllers`, `strictness = STRICT` (todo o nada), `activate_asap` y `timeout`. Mide lo que tarda |
| `main` | Las tres fases e imprime error, caída y tiempos. Código 0 si error < 0.02 rad, caída > 0.3 rad y ambos cambios correctos |

## Cómo funciona por dentro
```mermaid
flowchart LR
    CMD["/…/commands"] --> CP["control_posicion<br>(interfaz position)"]
    CMD --> CE["control_esfuerzo<br>(interfaz effort)"]
    CP --> PID["PID del plugin"]
    PID --> MOT["ctrl del motor"]
    CE --> MOT
    MOT --> MJ["MuJoCo"]
    SW["switch_controller (STRICT)<br>solo uno activo, cambio en un ciclo"] -.-> CP
    SW -.-> CE
```
El cambio es **atómico**: en el mismo ciclo de control se desactiva uno y se activa el otro. Nunca hay dos controladores escribiendo en la misma joint ni un ciclo sin nadie al mando. Con `STRICT`, si alguna de las dos operaciones no es posible, no se hace ninguna.

## Tests
```bash
colcon test --base-paths src/mujoco_tutorial --packages-select ex_4_2_interfaces_mando
colcon test-result --test-result-base build/ex_4_2_interfaces_mando --verbose
```
| Test | Qué verifica |
|---|---|
| `test_cambiar_modo.launch.py` | Launch sin ventana y `cambiar_modo`: termina con `OK` (error < 0.02 rad antes y después, cambios correctos) y una caída > 0.3 rad con par cero |

## Problemas frecuentes
| Síntoma | Causa y solución |
|---|---|
| Al arrancar: interfaz `effort` incompatible | El actuador del MJCF debe ser `motor` (o `general`) |
| En posición el brazo vibra y el par satura | Ganancias del PID demasiado altas para dt = 1/update_rate: ver la tabla de `pid.yaml` |
| `switch_controller` devuelve `ok: false` | El controlador que se activa no está cargado (falta `--inactive` en el spawner) o reclama joints de otro controlador activo que no se desactiva |
| `Command of at least one joint is out of limits` | Límites de velocidad del URDF aplicados al mando: normal con escalones |

## Para saber más
- [mujoco_ros2_control: joints e interfaces](../../../Thirdparty/mujoco_ros2_control/mujoco_ros2_control/docs/hardware_interface.rst).
- [controller_manager: cambio de controladores](https://control.ros.org/rolling/doc/ros2_control/controller_manager/doc/userdoc.html).
