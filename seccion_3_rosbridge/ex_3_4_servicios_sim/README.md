[← Volver a la Sección 3 – ROSbridge propio](../README.md)

# Ejemplo 3.4 – Servicios de simulación: reiniciar, pausar y añadir objetos [opcional]

> **Tipo de ejemplo:** paquete colcon `ament_python` con un nodo ROS 2.

Para entrenar o evaluar algoritmos hace falta controlar la simulación desde fuera:
- reiniciar el episodio **sin reiniciar el nodo**;
- pausarla para inspeccionarla;
- añadir objetos sobre la marcha.

Este nodo ofrece esas tres operaciones como servicios ROS 2 estándar (`std_srvs`). Añadir objetos usa `MjSpec.recompile`, que modifica el modelo **conservando el estado** de lo que ya se estaba simulando.

## Qué aprenderás
- Servicios ROS 2 en Python con `std_srvs/Trigger` y `std_srvs/SetBool`, sin interfaces propias.
- `MjSpec.recompile(m, d)`: cambiar el modelo en caliente sin perder el estado.
- La diferencia entre reiniciar el **estado** (`mj_resetData`) y reiniciar el **modelo** (recargar el `MjSpec`).
- A proteger la simulación cuando la tocan a la vez el hilo de física y los callbacks.
- Cómo debe comportarse `/clock` en pausa y al reiniciar.

## Requisitos previos
Ejemplos [1.5](../../seccion_1_fundamentos/ex_1_5_mjspec/) (MjSpec) y [3.1](../ex_3_1_nodo_simulador/).

## Compilarlo
```bash
cd ~/mujoco_tutorial
source /opt/ros/rolling/setup.bash && source .venv/bin/activate
colcon build --base-paths src/mujoco_tutorial --packages-select ex_3_4_servicios_sim
source install/setup.bash
```

## Ejecutarlo
```bash
ros2 launch ex_3_4_servicios_sim simulador.launch.py
# otra terminal:
ros2 service call /simulador_servicios/anadir_objeto std_srvs/srv/Trigger
ros2 service call /simulador_servicios/pausar std_srvs/srv/SetBool "{data: true}"
ros2 service call /simulador_servicios/pausar std_srvs/srv/SetBool "{data: false}"
ros2 service call /simulador_servicios/reiniciar std_srvs/srv/Trigger
ros2 topic echo /simulador_servicios/objetos geometry_msgs/msg/PoseArray
```

## Salida esperada
Se añaden tres esferas, se pausa, se reanuda y se reinicia:

![servicios](img/servicios.gif)

```
std_srvs.srv.Trigger_Response(success=True, message='objeto_0 añadido en t = 2.764 s')
std_srvs.srv.Trigger_Response(success=True, message='objeto_1 añadido en t = 4.366 s')
std_srvs.srv.SetBool_Response(success=True, message='en pausa')
std_srvs.srv.SetBool_Response(success=True, message='en marcha')
std_srvs.srv.Trigger_Response(success=True, message='mundo reiniciado (t = 0, sin objetos)')
```
En `~/objetos`, las esferas ya posadas tienen `z: 0.0496` (su radio menos la pequeña penetración del contacto).

## Estructura del ejemplo
```
ex_3_4_servicios_sim/
├── package.xml  setup.py  setup.cfg  resource/
├── img/servicios.gif
├── models/arena.xml                    # suelo y cuatro paredes
├── launch/simulador.launch.py
├── ex_3_4_servicios_sim/
│   ├── mundo.py                        # clase Mundo (sin ROS): pasos, pausa, reinicio, añadir
│   └── simulador_servicios.py          # nodo: servicios, /clock, ~/objetos
└── test/
    ├── test_unit_mundo.py
    └── test_servicios_launch.py
```

## Recorrido por los componentes

### `ex_3_4_servicios_sim/mundo.py` (sin ROS)
| Método | Descripción |
|---|---|
| `reiniciar()` | Recarga el `MjSpec` desde el fichero, compila y crea `MjData` nuevo. Así desaparecen los objetos añadidos: forman parte del **modelo**, y `mj_resetData` solo reiniciaría el estado |
| `anadir_esfera()` | `spec.worldbody.add_body(pos=[x, y, 0.5])`, `add_freejoint()` y `add_geom(type=SPHERE)`. Después `self.m, self.d = spec.recompile(self.m, self.d)` y `mj_forward` |
| `paso()` | Si no está en pausa, `mj_step` + `mj_forward` (magnitudes derivadas del estado actual, ver 3.1) |
| `posiciones()` | `xpos` de cada objeto añadido |

### `ex_3_4_servicios_sim/simulador_servicios.py`
| Elemento | Descripción |
|---|---|
| `~/reiniciar` (`Trigger`) | `mundo.reiniciar()` |
| `~/pausar` (`SetBool`) | `mundo.pausado = data`. La respuesta indica el estado |
| `~/anadir_objeto` (`Trigger`) | `mundo.anadir_esfera()`. La respuesta dice el nombre y el instante |
| `/clock` y `~/objetos` (`PoseArray`) | Cada 10 ms y cada 50 ms simulados. En pausa no se publican: el tiempo simulado no avanza |
| `threading.Lock` | Los servicios corren en el executor y la física en su hilo; sin el cerrojo, `recompile` podría cambiar el modelo a mitad de un `mj_step` |
| Ritmo en `bucle()` | Se marca con un contador propio de tiempo de pared, no con `d.time`, que vuelve a 0 al reiniciar y se congela en pausa |

## Cómo funciona por dentro: `recompile`
```mermaid
flowchart LR
    SP["spec (editable)"] -->|"add_body / add_geom"| SP2["spec'"]
    MD["(m, d)"] --> RC["spec'.recompile(m, d)"]
    SP2 --> RC
    RC --> M2["m': modelo con la esfera nueva"]
    RC --> D2["d': time, qpos, qvel de lo que ya había<br>+ la esfera nueva en su posición inicial"]
    D2 -->|"mj_forward"| D3["xpos, contactos… al día"]
```
`recompile` copia el estado por nombre de joint. Las magnitudes derivadas (`xpos`, contactos…) no se copian: hay que llamar a `mj_forward`. Lo detectó el test `test_anadir_conserva_el_estado_existente`.

## Tests
```bash
colcon test --base-paths src/mujoco_tutorial --packages-select ex_3_4_servicios_sim
colcon test-result --test-result-base build/ex_3_4_servicios_sim --verbose
```
| Test | Qué verifica |
|---|---|
| `test_unit_mundo.py` | Al añadir una segunda esfera, el tiempo y la posición de la primera no cambian (recompile conserva el estado) y la nueva aparece a 0.5 m. Las esferas reposan a z = radio ± 2 mm. En pausa el tiempo no avanza. Reiniciar deja t = 0, sin objetos y con un cuerpo menos |
| `test_servicios_launch.py` | Dos `anadir_objeto` → `~/objetos` con 2 poses en el suelo. `pausar(true)` → ningún `/clock` en 1 s; `pausar(false)` → vuelve. `reiniciar` → sin objetos y reloj por debajo de 0.5 s |

## Problemas frecuentes
| Síntoma | Causa y solución |
|---|---|
| `ros2 service call ... Trigger ""` falla | `Trigger` no lleva petición: omite el último argumento |
| Tras añadir un objeto, las posiciones salen a 0 | Falta `mj_forward` después de `recompile` |
| Al reiniciar siguen los objetos | `mj_resetData` no quita cuerpos: recarga el `MjSpec` |
| Bloqueos o fallos al añadir con la simulación en marcha | Protege el modelo con un cerrojo compartido entre servicios y física |

## Para saber más
- [MjSpec: `recompile`](https://mujoco.readthedocs.io/en/stable/programming/modeledit.html).
- [Servicios en ROS 2](https://docs.ros.org/en/rolling/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Py-Service-And-Client.html).
- `mujoco_ros2_control` ofrece servicios parecidos (`~/reset_world`, `~/set_pause`, `~/step_simulation`): ver la sección 4.
