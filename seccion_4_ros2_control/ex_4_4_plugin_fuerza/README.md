[← Volver a la Sección 4 – ros2_control a fondo](../README.md)

# Ejemplo 4.4 – Plugin propio de mujoco_ros2_control: sensor F/T de muñeca [opcional]

> **Tipo de ejemplo:** paquete colcon `ament_cmake` con un **plugin** C++ para `mujoco_ros2_control_plugins`. Usa el robot, los controladores y el PID del [ejemplo 4.2](../ex_4_2_interfaces_mando/).

`mujoco_ros2_control` se puede ampliar sin tocar su código con **plugins**: clases que el hardware carga al arrancar y que acceden al modelo y a los datos de MuJoCo en cada ciclo. Este ejemplo escribe uno que lee un sensor de fuerza/par de muñeca del MJCF (`<force>` + `<torque>`) y lo publica como `geometry_msgs/WrenchStamped`. Después se comprueba en tres posturas que mide exactamente la estática de la herramienta: F = m·g y τ = r × F.

## Qué aprenderás
- Sensores `<force>` y `<torque>` de MuJoCo: qué miden, en qué marco y con qué signo.
- La API de plugins: `init`, `update_read` / `update_write` / `pre_step` / `on_reset`, `cleanup`, y en qué hilo corre cada uno.
- A leer parámetros de un plugin (`mujoco_plugins.<instancia>.<parámetro>`) y a usar varias instancias del mismo plugin.
- A girar un vector del marco de un site al del mundo (`site_xmat`) y por qué hay que recalcular la cinemática en `update_read`.
- A exportar el plugin con pluginlib al índice de `mujoco_ros2_control_plugins`.

## Requisitos previos
Ejemplos [4.2](../ex_4_2_interfaces_mando/) y [4.3](../ex_4_3_controlador_impedancia/) (plugins con pluginlib).

## Compilarlo
```bash
cd ~/mujoco_tutorial
source /opt/ros/rolling/setup.bash && source .venv/bin/activate
colcon build --base-paths src/mujoco_tutorial --packages-up-to ex_4_4_plugin_fuerza
source install/setup.bash
```

## Ejecutarlo
```bash
ros2 launch ex_4_4_plugin_fuerza brazo.launch.py              # con visor
# otra terminal:
ros2 topic echo /fuerza_muneca
ros2 run ex_4_4_plugin_fuerza verificar_fuerza.py
```

## Salida esperada
Tres posturas estáticas. La flecha morada es la fuerza medida en la muñeca, reproducida desde `/joint_states` y `/fuerza_muneca` reales:

![fuerza](img/fuerza.gif)

```
$ ros2 run ex_4_4_plugin_fuerza verificar_fuerza.py
q=(-0.00, -0.00)  F=(-0.000, +0.000, +4.904) N  τ=(+0.0000, -0.2452, +0.0000) N·m  τ esperado y=-0.2452  error=0.03 %
q=(+0.50, -1.00)  F=(+0.000, +0.000, +4.905) N  τ=(+0.0000, -0.2153, +0.0000) N·m  τ esperado y=-0.2153  error=0.00 %
q=(-0.40, +1.20)  F=(-0.000, +0.000, +4.905) N  τ=(+0.0000, -0.1705, +0.0000) N·m  τ esperado y=-0.1705  error=0.01 %
```
- F = m·g = 0.5 × 9.81 = 4.905 N hacia arriba en cualquier postura.
- El par cambia con la postura: r × F depende de la distancia horizontal entre la muñeca y el centro de masas de la herramienta.

## Estructura del ejemplo
```
ex_4_4_plugin_fuerza/
├── CMakeLists.txt  package.xml
├── sensor_fuerza_muneca.xml        # descripción del plugin (pluginlib)
├── img/fuerza.gif
├── src/sensor_fuerza_muneca.cpp    # el plugin
├── mjcf/
│   ├── brazo_herramienta.xml       # brazo del 4.2 + herramienta de 0.5 kg + sensores
│   └── escena.xml
├── config/plugins.yaml             # dos instancias del plugin
├── launch/brazo.launch.py          # URDF y controladores del 4.2 + este MJCF + plugins
├── scripts/verificar_fuerza.py     # F y τ medidos frente a la estática
└── test/test_fuerza.launch.py
```

## Recorrido por los componentes

### `mjcf/brazo_herramienta.xml`
| Elemento | Significado |
|---|---|
| `<body name="herramienta" pos="0.4 0 0">` sin joint | Soldada rígidamente al antebrazo |
| `<site name="muneca"/>` dentro de `herramienta` | El site de un sensor de fuerza debe pertenecer al cuerpo **hijo** |
| `<geom ... pos="0.05 0 0" mass="0.5"/>` | Centro de masas 5 cm más allá de la muñeca |
| `<force name="muneca_force" site="muneca"/>`, `<torque name="muneca_torque" .../>` | Fuerza y par que el padre (antebrazo) ejerce sobre el hijo, en el marco del site. En reposo, +m·g hacia arriba. Los sufijos `_force`/`_torque` siguen el convenio de `mujoco_ros2_control` |

### `src/sensor_fuerza_muneca.cpp`
| Método | Hilo | Qué hace |
|---|---|---|
| `init(node, model, data)` | Al cargar | Lee los parámetros con el prefijo `mujoco_plugins.<node->get_sub_namespace()>.`. Localiza `<sensor>_force` y `<sensor>_torque` (`sensor_adr`) y su site (`sensor_objid`). Crea el publicador |
| `update_read(model, data)` | Control, cada `read()` | Limita la frecuencia (con tolerancia de redondeo). `mj_kinematics(model, data)`: en esta copia solo están al día `qpos`, `sensordata`… y `site_xmat` estaría viejo. Gira F y τ con `mju_mulMatVec3(site_xmat, ·)` si `expresar_en: mundo`. Publica el `WrenchStamped` con sello de tiempo simulado |
| `cleanup()` | Al descargar | Obligatorio (virtual puro): libera publicador y nodo |
| `PLUGINLIB_EXPORT_CLASS(..., MuJoCoROS2ControlPluginBase)` | | Registro en pluginlib |

| Parámetro | Por defecto | Descripción |
|---|---|---|
| `sensor` | `muneca` | Nombre base de los sensores del MJCF |
| `topic` | `fuerza_muneca` | Relativo: cuelga del nodo del plugin (`/<instancia>/…`). Absoluto: `/fuerza_muneca` |
| `frame_id` | `mundo` | Marco del mensaje |
| `expresar_en` | `mundo` | `mundo` (girado) o `sensor` (marco del site) |
| `publish_rate` | 100 | Hz |

### `config/plugins.yaml`
`mujoco_plugins.<instancia>.type` = nombre en el XML (`ex_4_4_plugin_fuerza/SensorFuerzaMuneca`) y el resto son parámetros. Hay **dos instancias** del mismo plugin:
- `sensor_muneca` → `/fuerza_muneca`, en el marco del mundo;
- `sensor_muneca_local` → `/fuerza_muneca_local`, en el marco del sensor con `frame_id: muneca`, un link fijo que se añadió al URDF del 4.2 en el mismo punto que el site.

### `launch/brazo.launch.py`
URDF del 4.2 con `mujoco_model:=` apuntando a la escena de este ejemplo, los controladores del 4.2 (`control_posicion` con PID) y `plugins.yaml` añadido a los parámetros de `ros2_control_node`.

### `scripts/verificar_fuerza.py`
Para tres posturas: manda la posición y espera 4 s. Lee `/fuerza_muneca` y calcula con MuJoCo, en la postura medida, F = (0, 0, m·g) y τ = (p_cdm − p_site) × F. Código 0 si el error es < 1 % en todas.

## Cómo funciona por dentro
```mermaid
flowchart TB
    subgraph HWI["mujoco_ros2_control (hardware)"]
        subgraph FIS["hilo de física"]
            PRE["pre_step de los plugins"] --> ST["mj_step"]
            ST --> PRE
        end
        subgraph CTL["hilo de control"]
            RD["read()"] --> UR["update_read de cada plugin"]
            UR --> CO["controladores"]
            CO --> WR["write()"]
            WR --> UW["update_write"]
        end
    end
    UR --> SFM["SensorFuerzaMuneca<br>sensordata _force y _torque<br>site_xmat con mj_kinematics"]
    SFM --> TOP["/fuerza_muneca"]
```
Los plugins corren **dentro del bucle de control**: no deben bloquearse. En `update_read` solo está al día el estado de control (`time`, `qpos`, `qvel`, `sensordata`, `ctrl`…); lo que se derive de la posición hay que recalcularlo, como aquí `site_xmat` con `mj_kinematics`.

## Tests
```bash
colcon test --base-paths src/mujoco_tutorial --packages-select ex_4_4_plugin_fuerza
colcon test-result --test-result-base build/ex_4_4_plugin_fuerza --verbose
```
| Test | Qué verifica |
|---|---|
| `test_fuerza.launch.py` | Launch sin ventana y `verificar_fuerza.py`: tres posturas, F y τ con **error < 1 %** frente a la estática |

## Problemas frecuentes
| Síntoma | Causa y solución |
|---|---|
| El topic aparece como `/sensor_muneca/fuerza_muneca` | El nodo del plugin tiene como espacio de nombres el nombre de la instancia: usa un topic absoluto |
| Publica a 66 Hz en vez de 100 | Comparación de tiempos sin tolerancia con ciclos de 5 ms: `t − último < periodo − ε` |
| La fuerza no gira con la muñeca o lleva retraso | `site_xmat` está viejo en `update_read`: llama a `mj_kinematics` |
| `Failed to load plugin` | El `type` no coincide con `name` del XML, o falta `pluginlib_export_plugin_description_file(mujoco_ros2_control_plugins …)` |

## Para saber más
- [Plugins de mujoco_ros2_control](../../../Thirdparty/mujoco_ros2_control/mujoco_ros2_control_plugins/doc/plugins.rst), entre ellos `fts_grav_comp_plugin`, que compensa el peso de la herramienta.
- [MuJoCo: sensores force y torque](https://mujoco.readthedocs.io/en/stable/XMLreference.html#sensor-force).
