# Ejemplo 3.2 – joint_states, TF y RViz sincronizados con la física

> **Tipo de ejemplo:** paquete colcon `ament_cmake` (C++ y launch). Reutiliza el nodo simulador del [ejemplo 3.1](../ex_3_1_nodo_simulador/).

Para ver en RViz lo que simula MuJoCo hay que describir el robot en URDF y dejar que `robot_state_publisher` calcule el árbol TF a partir de `/joint_states`. Pero ¿cómo saber que RViz dibuja **exactamente** lo que simula MuJoCo? Este ejemplo publica dos versiones del efector en TF: la del URDF y la que calcula MuJoCo. Un nodo C++ las compara en el mismo instante mientras el brazo se mueve. El error final es de 10⁻¹⁶ m, después de corregir dos problemas reales que el propio ejemplo destapó.

## Qué aprenderás
- A escribir un URDF equivalente a un MJCF: nombres de joints, ejes y orígenes.
- `robot_state_publisher`: `robot_description`, `use_sim_time` y su parámetro `publish_frequency`.
- tf2 en C++: `Buffer`, `TransformListener` y `lookupTransform` en un instante concreto.
- A lanzar RViz con una configuración propia y tiempo de simulación.
- Dos trampas de sincronización: el desfase de un paso de `mj_step` y el límite de 20 Hz de `robot_state_publisher`.

## Requisitos previos
[Ejemplo 3.1](../ex_3_1_nodo_simulador/) compilado.

## Compilarlo
```bash
cd ~/mujoco_tutorial
source /opt/ros/rolling/setup.bash && source .venv/bin/activate
colcon build --base-paths src/mujoco_tutorial --packages-up-to ex_3_2_tf_rviz
source install/setup.bash
```

## Ejecutarlo
```bash
ros2 launch ex_3_2_tf_rviz rviz.launch.py                 # simulador + robot_state_publisher + RViz
# otra terminal: mover el brazo y comparar ambos TF durante 5 s simulados
ros2 run ex_3_2_tf_rviz verificar_tf --ros-args -p use_sim_time:=true
```

## Salida esperada
RViz con el brazo moviéndose. Los marcos `efector` (URDF) y `mujoco/efector` (MuJoCo) están superpuestos:

![rviz](img/rviz.gif)

```
[INFO] [verificar_tf]: OK muestras=250 error medio=1.69e-16 m máximo=4.97e-16 m (tolerancia 1e-03)
[INFO] [verificar_tf]: peor caso en t=2.456 s (sello URDF − sello MuJoCo = 0.0000 s)
```

## Estructura del ejemplo
```
ex_3_2_tf_rviz/
├── CMakeLists.txt  package.xml
├── img/rviz.gif
├── urdf/brazo.urdf               # misma cinemática que models/brazo.xml del 3.1
├── rviz/brazo.rviz               # Grid (plano XZ), RobotModel, TF
├── launch/rviz.launch.py         # simulador + robot_state_publisher + RViz
├── src/verificar_tf.cpp          # compara TF del URDF y de MuJoCo
└── test/test_tf_sincronizado.launch.py
```

## Recorrido por los componentes

### `urdf/brazo.urdf`
| Elemento | Correspondencia con el MJCF |
|---|---|
| `<link name="mundo"/>` | Raíz del árbol: el `marco_mundo` del simulador |
| `<joint name="hombro" type="revolute">`, `<axis xyz="0 -1 0"/>` | `<joint name="hombro" axis="0 -1 0">`. Mismo nombre, porque `/joint_states` se asocia por nombre |
| `<joint name="codo">` con `<origin xyz="0.5 0 0"/>` | `<body name="antebrazo" pos="0.5 0 0">` |
| `<joint name="efector_fijo" type="fixed">`, `xyz="0.4 0 0"` | `<site name="efector" pos="0.4 0 0">` |
| `<cylinder>` con `rpy="0 1.5708 0"` | Los cilindros de URDF tienen el eje en Z; se tumban sobre X como las cápsulas del MJCF |

### `launch/rviz.launch.py`
| Nodo | Parámetros |
|---|---|
| `nodo_simulador` (3.1) | `sites_tf: [efector]`, para que publique `mundo → mujoco/efector` |
| `robot_state_publisher` | `robot_description` (el texto del URDF), `use_sim_time: True`, `publish_frequency: 500.0` |
| `rviz2` | `-d rviz/brazo.rviz`, `use_sim_time: True`. Se desactiva con `rviz:=false` |

### `src/verificar_tf.cpp`
| Paso | Código |
|---|---|
| Buffer y listener | `tf2_ros::Buffer buffer(nodo->get_clock())` y `tf2_ros::TransformListener listener(buffer, *nodo)`. En Rolling el listener recibe el nodo por **referencia** |
| Executor | `rclcpp::executors::SingleThreadedExecutor`. `rclcpp::spin_some(nodo)` está obsoleto |
| Esperar a `/clock` | Con `use_sim_time`, `now()` vale 0 hasta recibir el primer reloj |
| Mandos | Senoides en `/comandos` (tiempo simulado) |
| Comparación | `lookupTransform("mundo", "mujoco/efector", TimePointZero)` (la más reciente) y, **con su mismo sello**, `lookupTransform("mundo", "efector", sello, 0.1 s)` |
| Resultado | Error medio y máximo, y el peor instante. Código 0 si el máximo < `tolerancia` (1 mm) |

## Cómo funciona por dentro
```
 nodo_simulador ──/joint_states (100 Hz)──► robot_state_publisher ──/tf──► mundo→brazo→antebrazo (→efector, /tf_static)
       │                                                                          │
       └──────────────────────/tf──────────────────────────► mundo→mujoco/efector │
                                                                    verificar_tf: ‖Δ‖ en el mismo sello
```
Al montar el ejemplo, el error inicial era de 1 mm de media y 33 mm de máximo. Tenía dos causas, y ambas se dan en proyectos reales:
1. **`mj_step` deja las magnitudes derivadas un paso atrás.** Calcula `site_xpos` con el estado de antes de integrar y luego avanza `qpos`. El simulador publicaba `qpos(t)` junto a la pose del site de `t − 1 ms`. Solución: `mj_forward` después de `mj_step` (ver el [3.1](../ex_3_1_nodo_simulador/)).
2. **`robot_state_publisher` publica `/tf` a 20 Hz por defecto** (`publish_frequency`). Con `/joint_states` a 100 Hz, tf2 interpolaba entre muestras separadas 50 ms. Solución: `publish_frequency: 500.0`.

## Tests
```bash
colcon test --base-paths src/mujoco_tutorial --packages-select ex_3_2_tf_rviz
colcon test-result --test-result-base build/ex_3_2_tf_rviz --verbose
```
| Test | Qué verifica |
|---|---|
| `test_tf_sincronizado.launch.py` | Arranca el launch sin RViz y `verificar_tf`: código 0, más de 50 muestras y **error máximo < 1 mm** entre el TF del URDF y el de MuJoCo con el brazo en movimiento |

## Problemas frecuentes
| Síntoma | Causa y solución |
|---|---|
| RViz se retrasa o «salta» frente a la simulación | `publish_frequency` de `robot_state_publisher` (20 Hz por defecto) |
| `TransformListener`: `no member named get_node_base_interface` | En Rolling se pasa el nodo por referencia: `TransformListener(buffer, *nodo)` |
| RViz no muestra el robot | Falta `use_sim_time: True` (TF «del futuro») o el *Fixed Frame* no es `mundo` |
| El robot de RViz no coincide con el simulado | Nombres, ejes u orígenes del URDF distintos del MJCF: `verificar_tf` lo detecta |

## Para saber más
- [robot_state_publisher](https://github.com/ros/robot_state_publisher) (parámetros).
- [Tutoriales de tf2](https://docs.ros.org/en/rolling/Tutorials/Intermediate/Tf2/Tf2-Main.html).
- `mujoco_ros2_control` (sección 4) resuelve lo mismo dentro de ros2_control.
