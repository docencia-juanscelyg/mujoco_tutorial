[← Volver a la Sección 4 – ros2_control a fondo](../README.md)

# Ejemplo 4.1 – De URDF a MJCF con mujoco_ros2_control

> **Tipo de ejemplo:** paquete colcon `ament_cmake` sin C++: descripción, MJCF, configuración, launch y scripts. Usa `mujoco_ros2_control` compilado desde fuente en el [ejemplo 0.5](../../seccion_0_instalacion/ex_0_5_ros2_control_fuente/).

Casi todos los robots ROS tienen un URDF, pero MuJoCo necesita MJCF. Este ejemplo recorre el flujo completo con el brazo de la sección 3:
1. Describirlo en URDF/xacro con inercias y un bloque `<ros2_control>`.
2. Convertirlo a MJCF con el conversor de `mujoco_ros2_control`.
3. Simularlo con `ros2_control_node`, `joint_state_broadcaster` y `joint_trajectory_controller`.
4. Enviarle una trayectoria por acción.

Es lo mismo que el ROSbridge propio de la sección 3, pero con la pila estándar de ros2_control.

## Qué aprenderás
- Qué necesita un URDF para simularse: `<inertial>`, `<collision>` y el bloque `<ros2_control>` con el plugin `MujocoSystemInterface`.
- El conversor `make_mjcf_from_robot_description.py`: qué saca del URDF y qué hay que darle aparte (`mujoco_inputs`: opciones y actuadores).
- Cómo asocia `mujoco_ros2_control` las joints de ros2_control con los actuadores del MJCF: por nombre y por tipo.
- A lanzar `ros2_control_node`, los *spawners* de controladores y un cliente de `FollowJointTrajectory`.

## Requisitos previos
- Ejemplo [0.5](../../seccion_0_instalacion/ex_0_5_ros2_control_fuente/): `mujoco_ros2_control` en el workspace.
- Sección 3, sobre todo el [3.2](../../seccion_3_rosbridge/ex_3_2_tf_rviz/) (URDF del brazo).
- Para regenerar el MJCF: `trimesh` y `obj2mjcf` en el venv (están en `versions.yaml`).

## Compilarlo
```bash
cd ~/mujoco_tutorial
source /opt/ros/rolling/setup.bash && source .venv/bin/activate
colcon build --base-paths src/mujoco_tutorial --packages-select ex_4_1_urdf_a_mjcf
source install/setup.bash
```

## Ejecutarlo
```bash
ros2 launch ex_4_1_urdf_a_mjcf brazo.launch.py                    # con el visor Simulate de MuJoCo
ros2 launch ex_4_1_urdf_a_mjcf brazo.launch.py headless:=true     # sin ventana
# otra terminal:
ros2 run ex_4_1_urdf_a_mjcf enviar_trayectoria.py
ros2 control list_controllers
# regenerar el MJCF tras cambiar el URDF o las entradas:
bash src/mujoco_tutorial/seccion_4_ros2_control/ex_4_1_urdf_a_mjcf/scripts/generar_mjcf.sh
```

## Salida esperada
La trayectoria de tres puntos ejecutada en `mujoco_ros2_control`, reproducida desde el `/joint_states` real:

![trayectoria](img/trayectoria.gif)

```
$ ros2 run ex_4_1_urdf_a_mjcf enviar_trayectoria.py
resultado error_code=0  duración=4.68 s (reloj)  q final=(0.1956, -0.6013)  error=0.0044 rad

$ ros2 control list_controllers
joint_state_broadcaster joint_state_broadcaster/JointStateBroadcaster          active
controlador_trayectoria joint_trajectory_controller/JointTrajectoryController  active
```

## Estructura del ejemplo
```
ex_4_1_urdf_a_mjcf/
├── CMakeLists.txt  package.xml
├── img/trayectoria.gif
├── urdf/brazo.urdf.xacro          # cinemática, dinámica y <ros2_control>
├── mjcf/
│   ├── entradas_mujoco.xml        # lo que el URDF no expresa (opciones, actuadores)
│   ├── brazo_generado.xml         # salida del conversor (no editar a mano)
│   └── escena.xml                 # incluye el robot y añade suelo y luz
├── config/controladores.yaml      # controller_manager, broadcaster, trayectorias
├── launch/brazo.launch.py
├── scripts/
│   ├── generar_mjcf.sh            # xacro → URDF → MJCF
│   └── enviar_trayectoria.py      # cliente de FollowJointTrajectory
└── test/
    ├── test_mjcf_generado.py      # el MJCF conserva masas, joints y actuadores
    └── test_trayectoria.launch.py # trayectoria completa sin ventana
```

## Recorrido por los componentes

### `urdf/brazo.urdf.xacro`
| Parte | Descripción |
|---|---|
| `xacro:macro eslabon` | Cada eslabón es un cilindro tumbado sobre X con `<visual>`, `<collision>` e `<inertial>` (cilindro macizo: I_eje = m r²/2, I_⊥ = m(3r² + L²)/12). Sin inercias, el conversor no puede generar cuerpos simulables |
| `<joint name="hombro"/"codo">` | `axis="0 -1 0"`, `limit` y `<dynamics damping>`, que el conversor pasa a `range`, `actuatorfrcrange` y `damping` |
| `<ros2_control>` → `<hardware><plugin>` | `mujoco_ros2_control/MujocoSystemInterface` con los parámetros `mujoco_model` (la escena) y `headless` |
| `<joint>` dentro de `<ros2_control>` | Interfaz de mando `position`; estados `position`, `velocity` y `effort` |
| `xacro:arg headless`, `mujoco_model` | Se fijan desde el launch |

### `mjcf/entradas_mujoco.xml`
`<mujoco_inputs><raw_inputs>` se copia tal cual en el MJCF: `<option timestep integrator>` y los `<position>` de cada joint, con el mismo nombre que la joint de ros2_control. Según la [documentación del plugin](../../../Thirdparty/mujoco_ros2_control/mujoco_ros2_control/docs/hardware_interface.rst):

| Interfaz de mando | MuJoCo `position` | `velocity` | `motor` |
|---|---|---|---|
| `position` | nativa | con PID | con PID |
| `velocity` | no | nativa | con PID |
| `effort` | no | no | nativa |

### `mjcf/brazo_generado.xml` y `mjcf/escena.xml`
El conversor produce cuerpos con `<inertial>` explícito y dos geoms por eslabón:
- **visual**: `group` 2, sin colisión;
- **colisión**: `group` 3, con material `bright_orange` para distinguirla en el visor.

Añade un *site* por link y copia las entradas. `escena.xml` lo incluye (`<include>`) y añade lo que no es del robot, de modo que el robot se puede regenerar sin perder la escena.

### `config/controladores.yaml`
| Controlador | Tipo | Para qué |
|---|---|---|
| `controller_manager` | `update_rate: 100` | Bucle read → update → write a 100 Hz |
| `joint_state_broadcaster` | `joint_state_broadcaster/JointStateBroadcaster` | Estados → `/joint_states` |
| `controlador_trayectoria` | `joint_trajectory_controller/JointTrajectoryController` | Interpola la trayectoria y manda posiciones |

### `launch/brazo.launch.py`
| Nodo | Detalle |
|---|---|
| `robot_state_publisher` | `robot_description` = salida de xacro (`Command`), `use_sim_time` |
| `mujoco_ros2_control/ros2_control_node` | La versión del `controller_manager` que exige el plugin. Lee `/robot_description`, carga el hardware y este carga el MJCF |
| `spawner` × 2 | Cargan y activan los dos controladores (`--param-file`) |

### `scripts/enviar_trayectoria.py`
`ActionClient(FollowJointTrajectory, "/controlador_trayectoria/follow_joint_trajectory")`: tres puntos con su `time_from_start` (1.5, 3.0 y 4.5 s). Espera el resultado y compara con `/joint_states`. Sale con 0 si `error_code == 0` y el error final es menor de 0.02 rad.

### `scripts/generar_mjcf.sh`
1. `xacro` → URDF plano.
2. `make_mjcf_from_robot_description.py --save_only -u URDF -m entradas -o salida`.
3. Copia `mujoco_description_formatted.xml` con una cabecera «GENERADO».

## Cómo funciona por dentro
```mermaid
flowchart LR
    X["brazo.urdf.xacro"] -->|"xacro"| U["URDF"]
    U -->|"generar_mjcf.sh"| G["brazo_generado.xml"]
    EN["entradas_mujoco.xml"] --> G
    G -->|"include"| ESC["escena.xml (MuJoCo)"]
    U -->|"/robot_description"| N
    subgraph N["ros2_control_node"]
        CT["controlador_trayectoria"] -->|"write: ctrl de los position"| HW["MujocoSystemInterface"]
        HW -->|"read: qpos, qvel, fuerza"| JSB["joint_state_broadcaster"]
        HW -->|"read"| CT
    end
    HW -->|"mj_step"| ESC
    ACC["acción FollowJointTrajectory"] --> CT
    JSB --> JS["/joint_states"]
```
**kp y gravedad.** Con kp = 400 el brazo se quedaba a 0.03 rad del objetivo: el servo de posición no compensa la gravedad, y el error estacionario ≈ par de gravedad / kp ≈ 13.7/400. Con kp = 3000 queda en 0.004 rad. En el 4.3 se resuelve de otra forma: controlando en esfuerzo.

## Tests
```bash
colcon test --base-paths src/mujoco_tutorial --packages-select ex_4_1_urdf_a_mjcf
colcon test-result --test-result-base build/ex_4_1_urdf_a_mjcf --verbose
```
| Test | Qué verifica |
|---|---|
| `test_mjcf_generado.py` | Masas 2.5 y 1.1 kg; inercia axial 0.002 kg·m² (= m r²/2); eje, rango y amortiguamiento de las joints; 2 actuadores con kp = 3000 y `timestep` 0.001 (de las entradas); las geoms visuales no colisionan |
| `test_trayectoria.launch.py` | Launch sin ventana y `enviar_trayectoria.py`: la acción termina con éxito y el error final es < 0.02 rad |

## Problemas frecuentes
| Síntoma | Causa y solución |
|---|---|
| `No module named 'trimesh'` / `obj2mjcf` no encontrado al convertir | Instala ambos en el venv con las versiones de `versions.yaml` ([FAQ](../../docs/FAQ.md)) |
| Error al arrancar: interfaz incompatible con el actuador | Mira la tabla de compatibilidades: p. ej. `effort` exige un actuador `motor` |
| La trayectoria termina pero el brazo no llega | Gravedad frente a kp ([FAQ](../../docs/FAQ.md)) |
| El conversor genera colisiones entre eslabones | Revisa `<collision>` en el URDF; las geoms de colisión van en el grupo 3 |

## Para saber más
- [mujoco_ros2_control: configuración del hardware](../../../Thirdparty/mujoco_ros2_control/mujoco_ros2_control/docs/hardware_interface.rst) y [herramientas](../../../Thirdparty/mujoco_ros2_control/mujoco_ros2_control/docs/tools.rst).
- [joint_trajectory_controller](https://control.ros.org/rolling/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html).
