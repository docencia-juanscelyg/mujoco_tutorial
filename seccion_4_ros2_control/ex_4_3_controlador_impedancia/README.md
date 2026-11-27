[← Volver a la Sección 4 – ros2_control a fondo](../README.md)

# Ejemplo 4.3 – Controlador propio: impedancia articular

> **Tipo de ejemplo:** paquete colcon `ament_cmake` con un **plugin** de controlador de ros2_control (C++). Usa el robot con motores del [ejemplo 4.2](../ex_4_2_interfaces_mando/).

Los controladores estándar (trayectorias, *forward*) mandan posiciones. Para interactuar con el entorno, como empujar, guiar a mano o absorber golpes, interesa que cada articulación se comporte como un **muelle con amortiguador**:

τ = K·(q_ref − q) − D·q̇

Este ejemplo escribe ese controlador de impedancia como plugin de `controller_interface::ControllerInterface`. Lo carga el `controller_manager` como cualquier otro. Después se comprueba con MuJoCo que el robot se comporta **exactamente** como un muelle de rigidez K.

## Qué aprenderás
- La anatomía de un controlador de ros2_control: ciclo de vida (`on_init`, `on_configure`, `on_activate`, `update`) e interfaces que reclama.
- A leer estados (`get_optional<double>()`) y escribir mandos (`set_value`) en la API de Rolling.
- A pasar datos de un callback al bucle de tiempo real sin bloquearlo (`realtime_tools::RealtimeThreadSafeBox`).
- A exportar el plugin con `pluginlib` (XML + `PLUGINLIB_EXPORT_CLASS` + `pluginlib_export_plugin_description_file`).
- A validar una ley de control contra el modelo: en equilibrio, K·Δq = g(q).

## Requisitos previos
Ejemplos [4.1](../ex_4_1_urdf_a_mjcf/) y [4.2](../ex_4_2_interfaces_mando/), con la interfaz `effort` y actuadores `motor`.

## Compilarlo
```bash
cd ~/mujoco_tutorial
source /opt/ros/rolling/setup.bash && source .venv/bin/activate
colcon build --base-paths src/mujoco_tutorial --packages-up-to ex_4_3_controlador_impedancia
source install/setup.bash
```

## Ejecutarlo
```bash
ros2 launch ex_4_3_controlador_impedancia impedancia.launch.py            # con visor: empuja el brazo con el ratón
# otra terminal:
ros2 topic pub -r 10 /impedancia/referencia std_msgs/msg/Float64MultiArray "{data: [0.5, -0.5]}"
ros2 run ex_4_3_controlador_impedancia verificar_rigidez.py
```
En el visor Simulate, doble clic sobre un eslabón para seleccionarlo y Ctrl + arrastrar con el botón derecho aplica una fuerza (con el izquierdo, un par): el brazo cede y vuelve como un muelle.

## Salida esperada
Tres referencias; el brazo se queda algo por debajo de cada una porque el «muelle» sostiene su peso:

![impedancia](img/impedancia.gif)

```
$ ros2 run ex_4_3_controlador_impedancia verificar_rigidez.py
q_ref=[0.5, -0.5]  q equilibrio=(0.4154, -0.5357)  |q̇|=0.0000
K·(q_ref−q)=(12.689, 2.143) N·m   g(q)=(12.689, 2.143) N·m   error relativo=0.00 %
```
El muelle del hombro (K = 150 N·m/rad) cede 0.085 rad para sostener 12.7 N·m de gravedad, exactamente lo que predice la ley.

## Estructura del ejemplo
```
ex_4_3_controlador_impedancia/
├── CMakeLists.txt  package.xml
├── controlador_impedancia.xml                  # descripción del plugin (pluginlib)
├── img/impedancia.gif
├── include/ex_4_3_controlador_impedancia/
│   ├── ley_impedancia.hpp                      # τ = K·e − D·q̇ (sin ROS)
│   └── controlador_impedancia.hpp
├── src/controlador_impedancia.cpp              # el plugin
├── config/controladores.yaml                   # broadcaster + impedancia (K, D)
├── launch/impedancia.launch.py                 # robot del 4.2 + este controlador
├── scripts/verificar_rigidez.py                # K·(q_ref − q) frente a g(q) de MuJoCo
└── test/
    ├── test_unit_ley.cpp
    └── test_rigidez.launch.py
```

## Recorrido por los componentes

### `include/.../ley_impedancia.hpp`
`calcular_par(K, D, q_ref, q, q̇)` devuelve τᵢ = Kᵢ(q_refᵢ − qᵢ) − Dᵢ q̇ᵢ. No depende de ROS, así que la prueba un gtest. Lanza `std::invalid_argument` si los tamaños no coinciden.

### `src/controlador_impedancia.cpp`
| Método | Qué hace |
|---|---|
| `on_init()` | `auto_declare` de `joints`, `rigidez` y `amortiguamiento`; sus valores llegan del YAML |
| `on_configure()` | Lee y valida los parámetros. Crea la suscripción `~/referencia` (`Float64MultiArray`), que guarda la referencia en un `RealtimeThreadSafeBox` |
| `command_interface_configuration()` | `INDIVIDUAL`: `hombro/effort`, `codo/effort` |
| `state_interface_configuration()` | `INDIVIDUAL`: `<joint>/position` y `<joint>/velocity` |
| `on_activate()` | Localiza cada interfaz **por nombre** (`get_name()`), sin suponer el orden. Fija la referencia en la posición actual para que el robot no dé un salto |
| `update()` | Lee q y q̇ con `get_optional<double>()`, obtiene q_ref con `referencia_.get()`, llama a `calcular_par` y escribe con `set_value(τ)` |
| `PLUGINLIB_EXPORT_CLASS(...)` | Registra la clase como `controller_interface::ControllerInterface` |

**¿Por qué el *box*?** `update()` corre en el hilo de tiempo real del `controller_manager`, y el callback de la referencia en el del executor. Un `std::mutex` podría bloquear el tiempo real. `RealtimeThreadSafeBox` está pensado para eso.

### `controlador_impedancia.xml` y `CMakeLists.txt`
| Elemento | Para qué |
|---|---|
| `<class name="ex_4_3_controlador_impedancia/ControladorImpedancia" type="impedancia::ControladorImpedancia" base_class_type="controller_interface::ControllerInterface">` | Nombre con el que se pide en el YAML (`type:`), clase C++ y clase base |
| `add_library(... SHARED ...)` | Los plugins son librerías compartidas que se cargan en ejecución |
| `pluginlib_export_plugin_description_file(controller_interface controlador_impedancia.xml)` | Lo registra en el índice de plugins de `controller_interface` |

### `config/controladores.yaml`
`update_rate: 500` y `impedancia` con `type: ex_4_3_controlador_impedancia/ControladorImpedancia`, `rigidez: [150, 60]` N·m/rad y `amortiguamiento: [12, 3]` N·m·s/rad.

### `scripts/verificar_rigidez.py`
1. Manda q_ref = (0.5, −0.5) durante 5 s.
2. Lee el equilibrio de `/joint_states`.
3. Calcula g(q) con MuJoCo sobre el MJCF del 4.2: `qfrc_bias` con q̇ = 0 tras `mj_forward`.
4. Compara con K·(q_ref − q). Código 0 si el error es < 3 % y el brazo está quieto.

## Cómo funciona por dentro
```mermaid
flowchart LR
    REF["/impedancia/referencia"] --> CB["callback"]
    CB --> BOX["RealtimeThreadSafeBox"]
    subgraph CM["controller_manager (500 Hz)"]
        RD["read"] --> UP["update()<br>τ = K(q_ref − q) − D q̇"]
        UP --> WR["write"]
    end
    BOX --> UP
    HW["MujocoSystemInterface"] -->|"hombro/position, velocity"| RD
    WR -->|"hombro/effort"| HW
    HW -->|"ctrl del motor = τ"| MJ["MuJoCo"]
```
En equilibrio, q̇ = 0 y el par del muelle equilibra la gravedad: K·(q_ref − q) = g(q). Por eso la comparación con `qfrc_bias` es una prueba directa de la ley. Para que el brazo **llegue** a q_ref habría que sumar g(q) como prealimentación. Esa es la impedancia con compensación de gravedad, que exige conocer el modelo (sección 2.3).

## Tests
```bash
colcon test --base-paths src/mujoco_tutorial --packages-select ex_4_3_controlador_impedancia
colcon test-result --test-result-base build/ex_4_3_controlador_impedancia --verbose
```
| Test | Qué verifica |
|---|---|
| `test_unit_ley` | Valores conocidos de la ley; par cero en la referencia y en reposo; tamaños distintos → excepción |
| `test_rigidez.launch.py` | Con el controlador cargado por el `controller_manager`, en equilibrio K·(q_ref − q) = g(q) con **error < 3 %** |

## Problemas frecuentes
| Síntoma | Causa y solución |
|---|---|
| `Loader for controller ... not found` | Falta `pluginlib_export_plugin_description_file` o el `type:` no coincide con `name` en el XML |
| El controlador no se activa: interfaz `effort` no disponible | El URDF debe declarar `<command_interface name="effort"/>` y el actuador ser `motor` (4.2) |
| `get_value()` obsoleto | En Rolling: `get_optional<double>()` y `set_value(v)`, que devuelve `bool` |
| El brazo se queda por debajo de la referencia | Es lo esperado: la gravedad comprime el muelle. Compénsala si quieres llegar exacto |

## Para saber más
- [Escribir un controlador](https://control.ros.org/rolling/doc/ros2_control/controller_interface/doc/writing_new_controller.html).
- N. Hogan, *Impedance control: an approach to manipulation*, ASME J. Dyn. Sys., 1985.
- [realtime_tools](https://github.com/ros-controls/realtime_tools).
