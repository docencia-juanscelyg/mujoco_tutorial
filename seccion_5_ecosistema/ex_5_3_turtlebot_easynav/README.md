[← Volver a la Sección 5 – Ecosistema ROS sobre MuJoCo](../README.md)

# Ejemplo 5.3 – TurtleBot3 en MuJoCo navegando con EasyNav

> **Tipo de ejemplo:** paquete colcon `ament_python` con dos nodos ROS 2. Usa EasyNav, clonado y compilado en `src/Thirdparty`.

Un TurtleBot3 Burger (modelo MJCF de ROBOTIS) se acopla con `MjSpec` en la escena aleatoria del [ejemplo 1.5](../../seccion_1_fundamentos/ex_1_5_mjspec/). Recorre una lista de waypoints con **EasyNav**, el sistema de navegación del Intelligent Robotics Lab (URJC):
- mapa de costes;
- localización AMCL;
- planificador A*;
- controlador Regulated Pure Pursuit.

El simulador es un nodo propio, como los de la [sección 3](../../seccion_3_rosbridge/). Publica las interfaces que espera cualquier pila de navegación:
- `/clock`;
- `/odom` por encoders, con su TF;
- `/scan`;
- el **mapa**, generado a partir de la propia escena de MuJoCo.

Con la semilla 3, el robot llega a la meta sin tocar ningún obstáculo y el AMCL se equivoca de media **1.2 cm**.

## Qué aprenderás
- A integrar MuJoCo con una pila de navegación completa sin `ros2_control`: odometría, láser, TF y `cmd_vel`.
- A reutilizar un modelo de terceros con `MjSpec` y a **corregirlo** antes de acoplarlo. El TB3 de Menagerie desliza un 22 %: hay que entender por qué.
- A convertir una escena de MuJoCo en un mapa de ocupación (`nav_msgs/OccupancyGrid`) y a entregárselo a EasyNav en tiempo de ejecución.
- La estructura de EasyNav:
  - `system_main` y sus nodos de ciclo de vida;
  - plugins por tipo;
  - un único fichero de parámetros;
  - control por mensajes `NavigationControl` en lugar de acciones.
- A enviar varios waypoints con el `GoalManagerClient` de Python.
- Dos problemas de integración reales: QoS incompatible y sesgo del AMCL por cómo se rasteriza el mapa.

## Requisitos previos
- Ejemplos [1.5](../../seccion_1_fundamentos/ex_1_5_mjspec/) (`MjSpec`, `attach`, la escena aleatoria), [3.1](../../seccion_3_rosbridge/ex_3_1_nodo_simulador/) (nodo simulador y `/clock`) y [3.3](../../seccion_3_rosbridge/ex_3_3_sensores_ros/) (`LaserScan` con rayos).
- EasyNav y `robotis_mujoco_menagerie` clonados en `src/Thirdparty` con los commits de [versions.yaml](../../versions.yaml) (`fuentes.easynav`, `fuentes.easynav_plugins`, `fuentes.yaets`, `fuentes.robotis_mujoco_menagerie`), y EasyNav compilado:
  ```bash
  cd ~/mujoco_tutorial
  source /opt/ros/rolling/setup.bash && source .venv/bin/activate
  colcon build --base-paths src/Thirdparty --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
      --packages-up-to easynav_system easynav_support_py easynav_costmap_maps_manager \
      easynav_costmap_localizer easynav_costmap_planner easynav_regulated_pp_controller
  ```
  En Rolling no hay paquetes apt de EasyNav (solo para Lyrical). Por eso se compila desde la rama `rolling`.

## Compilarlo
```bash
cd ~/mujoco_tutorial
source /opt/ros/rolling/setup.bash && source .venv/bin/activate
colcon build --base-paths src/mujoco_tutorial --packages-select ex_5_3_turtlebot_easynav
source install/setup.bash
```

## Ejecutarlo
```bash
ros2 launch ex_5_3_turtlebot_easynav navegacion.launch.py rviz:=true waypoints:=true
```
Por partes, en terminales distintas:
```bash
ros2 launch ex_5_3_turtlebot_easynav navegacion.launch.py rviz:=true        # simulador + EasyNav
ros2 run ex_5_3_turtlebot_easynav navegar_waypoints --ros-args -p use_sim_time:=true \
    -p waypoints:="[0.0, -2.3, 2.3, -2.3, 2.3, 2.3]"
```
En RViz también se puede mandar un objetivo con **2D Goal Pose**, que publica en `/goal_pose`; el GoalManager de EasyNav lo escucha.

## Salida esperada
RViz (time-lapse, una imagen por segundo). Se ven:
- el mapa estático y el costmap inflado (magenta y morado);
- los impactos del láser (amarillo);
- las partículas del AMCL (azul) y la pose estimada (flecha roja);
- el camino que planifica EasyNav hasta el waypoint actual (verde).

![navegacion](img/navegacion.gif)

```
$ ros2 launch ex_5_3_turtlebot_easynav navegacion.launch.py waypoints:=true
[simulador_tb3]: Escena semilla=3: ngeom=27, nu=2
[navegar_waypoints]: Enviando 3 waypoints
[navegar_waypoints]: estado=ACCEPTED_AND_NAVIGATING restante=2.92 m
...
[navegar_waypoints]: estado=ACCEPTED_AND_NAVIGATING restante=0.52 m
[navegar_waypoints]: Navigation succesfully finished
[navegar_waypoints]: Resultado: NAVIGATION_FINISHED; pose real (2.18, 2.25); error al último waypoint 0.126 m; tiempo 73.1 s
```
Medido a la vez con `/pose_real` y `/localizer_node/costmap/pose`:
```
AMCL: error medio=0.012 m  máximo=0.036 m  final=0.025 m;  colisiones=0
```
- `restante` es la distancia al waypoint **actual**: baja hasta casi 0 y vuelve a subir al pasar al siguiente.
- El error al último waypoint (0.13 m) está dentro de la tolerancia de llegada de EasyNav, `position_tolerance: 0.15`.

## Estructura del ejemplo
```
ex_5_3_turtlebot_easynav/
├── package.xml  setup.py  setup.cfg  resource/
├── img/navegacion.gif
├── ex_5_3_turtlebot_easynav/
│   ├── mundo_tb3.py            # escena 1.5 + TB3 adaptado, mapa de ocupación, lidar (sin ROS)
│   ├── cinematica.py           # cinemática diferencial y odometría por encoders (sin ROS)
│   ├── simulador_tb3.py        # nodo: física + /clock, /odom, TF, /scan, mapa, /pose_real
│   └── navegar_waypoints.py    # nodo: envía los waypoints a EasyNav y espera el resultado
├── config/easynav_tb3.yaml     # parámetros de todos los nodos de EasyNav
├── launch/navegacion.launch.py # simulador + system_main (+ RViz, + waypoints)
├── rviz/easynav_tb3.rviz
└── test/
    ├── test_unit_cinematica.py
    ├── test_unit_mundo.py
    └── test_navegacion_launch.py
```
Al instalar, `setup.py` copia también `../../seccion_1_fundamentos/ex_1_5_mjspec/generador_escenas.py` a `share/ex_5_3_turtlebot_easynav/escena/`. La escena se reutiliza sin duplicar código.

## Recorrido por los componentes

### `mundo_tb3.py` – el mundo (sin ROS)
| Función | Descripción | Cómo lo hace |
|---|---|---|
| `cargar_generador(ruta)` | Importa el generador del 1.5 desde su fichero | `importlib.util.spec_from_file_location` + `exec_module` |
| `adaptar_tb3(robot, kv)` | Corrige el MJCF de ROBOTIS antes de acoplarlo | Ver la tabla siguiente |
| `construir_mundo(gen, ruta_tb3, semilla)` | Escena + robot en el inicio, mirando a la meta | `gen.construir_spec`, `MjSpec.from_file`, `adaptar_tb3`, `add_frame` y `spec.attach(robot, prefix="tb3_", frame=marco)` |
| `rasterizar(m, d, lado, resolucion)` | Mapa de ocupación de obstáculos y paredes | Centro de cada celda al marco local de cada geom, `Rᵀ(p − geom_xpos)`, y prueba de caja o cilindro **dilatada media celda** |
| `celda(x, y, origen, res)` | Celda que contiene un punto | División entera |
| `barrido_lidar(m, d, site, ángulos, …)` | 360 distancias en el plano del site | Un único `mj_multiRay` desde el site `lidar`, excluyendo el cuerpo del robot. Fuera de rango → `inf` |

Ajustes de `adaptar_tb3`, que se miden en `test_tb3_original_desliza_y_adaptado_no`:

| Problema del MJCF original | Efecto | Ajuste con `MjSpec` |
|---|---|---|
| La rueda loca declara `friction="0.0001"` y `condim="1"`, pero MuJoCo usa el **máximo** de las dos geoms en contacto | Contra el suelo tiene μ = 1 y frena el robot | `priority = 1`: mandan los parámetros de la esfera |
| La malla de colisión del chasis toca el suelo | Otra fuerza de rozamiento | Se desactiva (`contype = conaffinity = 0`) y se añade un cilindro `chasis_colision` 2 cm por encima del suelo |
| `kv = 0.1` en los servos de velocidad de las ruedas | La rueda se queda un 30 % por debajo de la consigna | `gainprm[0] = kv`, `biasprm[2] = −kv` con kv = 1 (la escena usa `implicitfast`) |
| No hay site para el láser | — | `add_site("lidar")` en el centro del LDS, a 0.19 m |

Con el original, el robot avanza al 78 % de ω·r. Con los tres ajustes, al 99 %, y la odometría por encoders es fiable (< 2 cm en 10 s).

### `cinematica.py` – robot diferencial (sin ROS ni MuJoCo)
| Elemento | Descripción |
|---|---|
| `ruedas_desde_twist(v, w, r, L, w_max)` | ω_i = (v − ωL/2)/r y ω_d = (v + ωL/2)/r. Si una rueda satura, escala las dos por igual: conserva la curvatura v/ω |
| `OdometriaRuedas.actualizar(φ_i, φ_d, dt)` | A partir de los incrementos de los encoders: Δs = r(Δφ_d + Δφ_i)/2 y Δθ = r(Δφ_d − Δφ_i)/L. Integra con el rumbo del punto medio, θ + Δθ/2. El marco `odom` nace en la primera lectura |
| `quat_yaw`, `yaw_de_quat` | Conversión entre guiñada y cuaternión (w, x, y, z) |

### `simulador_tb3.py` – nodo simulador
| Elemento | Descripción | Cómo lo hace |
|---|---|---|
| Parámetros | `semilla` (3), `obstaculos` (12), `factor_tiempo_real` (1.0), `ruta_tb3` y `topic_mapa` | `ruta_tb3` vacío → `src/Thirdparty/...` del workspace, desde `TUTORIAL_WS` o `get_package_prefix` |
| `publicar_mapa()` | Entrega el mapa a EasyNav | `OccupancyGrid` (100 ocupado, 0 libre, fila 0 abajo) en `/maps_manager_node/costmap/incoming_map` con QoS `TRANSIENT_LOCAL`: EasyNav lo recibe aunque arranque después |
| `publicar_estaticos()` | TF fijos | `base_footprint → base_link` (identidad: el cuerpo `base` está a ras de suelo) y `base_link → base_scan` en `POS_LIDAR` |
| `al_recibir_cmd()` | Orden de velocidad | Suscripción a `cmd_vel_stamped` (`TwistStamped`). Guarda (v, ω) y el instante simulado |
| `bucle()` | Hilo de simulación a tiempo real × `factor_tiempo_real` | (v, ω) → `ruedas_desde_twist` → `ctrl`, `mj_step` + `mj_forward`. Si no llegan órdenes en 0.5 s, el robot se para |
| `publicar()` | Cada mensaje a su frecuencia, contando milisegundos simulados enteros | `/clock` a 100 Hz; `/odom` y TF `odom → base_footprint` a 50 Hz; `/scan`, `/pose_real` y `/colisiones` a 10 Hz |
| `publicar_odom()` | Odometría | `OdometriaRuedas` con los ángulos `qpos` de las dos ruedas |
| `publicar_scan()` | Láser | `barrido_lidar` → `LaserScan` (360 rayos, 0.12–3.5 m) con QoS **RELIABLE**, que es lo que pide el `sensors_node` de EasyNav ([FAQ #35](../../docs/FAQ.md)) |
| `contar_colisiones()` | Métrica para el test | Pasos con algún contacto entre una geom del robot y algo que no sea el suelo (`body_rootid` identifica las del robot) |
| `publicar_real()` | Verdad del simulador | Pose del cuerpo `tb3_base` en el marco `map`, que coincide con el mundo de MuJoCo |

### `navegar_waypoints.py` – cliente de EasyNav
| Elemento | Descripción |
|---|---|
| `GoalManagerClient(self)` | Cliente oficial (`easynav_goalmanager_py`, paquete `easynav_support_py`). Publica y escucha en `/easynav_control` mensajes `easynav_interfaces/NavigationControl` y lleva la máquina de estados `SENT_GOAL → ACCEPTED_AND_NAVIGATING → NAVIGATION_FINISHED/FAILED…` |
| `construir_goals(xy, stamp)` | Un `nav_msgs/Goals` con un `PoseStamped` por waypoint, en el marco `map`. Cada uno mira en la dirección con que se llega a él |
| `ejecutar()` | `wait_for_server()` empareja en los dos sentidos. Luego hace `send_goals()` y espera, con `spin_once`, a un estado final. Informa de `distance_to_goal` cada 5 s y compara la última `/pose_real` con el último waypoint. Devuelve 0 solo con `NAVIGATION_FINISHED` |
| Parámetros | `waypoints` (lista plana x1, y1, x2, y2…; por defecto `[1, −1, −1, 1, 2.3, 2.3]`) y `timeout` (240 s) |

Un solo `REQUEST` lleva todos los waypoints. El GoalManager los recorre en orden y quita cada uno de la lista al alcanzarlo.

### `config/easynav_tb3.yaml`
Un bloque `<nodo>: ros__parameters:` por cada nodo que crea `system_main`. Adaptado de los `costmap.rpp.params.yaml` de `easynav_playgrounds` (Apache 2.0).

| Nodo | Plugin | Parámetros clave |
|---|---|---|
| `controller_node` | `easynav_regulated_pp_controller/RegulatedPurePursuitController` | `use_cmd_vel_stamped: true`; límites del TB3 (0.2 m/s, 1.5 rad/s); `lookahead_dist` 0.35 m; `yaw_goal_tolerance: 3.2`: los waypoints no exigen orientación |
| `localizer_node` | `easynav_costmap_localizer/AMCLLocalizer` | 200 partículas; `initial_pose` = inicio de la escena (−2.3, −2.3, π/4); usa `/odom` |
| `maps_manager_node` | `easynav_costmap_maps_manager/CostmapMapsManager` | Sin `package`/`map_path_file`: el mapa llega por `incoming_map`. Filtros `obstacles` (puntos del láser) e `inflation` (0.35 m) |
| `planner_node` | `easynav_costmap_planner/CostmapPlanner` | A* sobre el costmap, replanifica a 1 Hz |
| `sensors_node` | — | `laser1`: topic `scan`, tipo `sensor_msgs/msg/LaserScan` |
| `system_node` | — | `robot_geometry` del Burger (radio 0.11 m) y `position_tolerance` 0.15 m |

`recovery_node` no aparece: sin parámetros, EasyNav carga `easynav_recovery/DummyRecoveryManager`.

### `launch/navegacion.launch.py`
| Acción | Descripción |
|---|---|
| `simulador_tb3` | Con `semilla` y `factor_tiempo_real` |
| `system_main` (`easynav_system`) | Un proceso con todos los nodos de EasyNav. Los lleva por su ciclo de vida. Arranca a los 2 s, con `/clock`, TF y mapa ya disponibles |
| `rviz2` | Solo con `rviz:=true` |
| `navegar_waypoints` | Solo con `waypoints:=true`, a los 6 s |

### `rviz/easynav_tb3.rviz`
Adaptado del de `easynav_playground_kobuki`.

| Display | Topic |
|---|---|
| Map | `/maps_manager_node/costmap/map` (estático) y `/maps_manager_node/costmap/dynamic_map` (costmap) |
| LaserScan | `/scan` |
| PoseArray / PoseWithCovariance | `/localizer_node/costmap/particles` y `/localizer_node/costmap/pose` |
| Path | `/planner_node/costmap/path` |

La vista es cenital ortográfica (`TopDownOrtho`).

## Cómo funciona por dentro
```mermaid
flowchart LR
    subgraph SIM["MuJoCo (simulador_tb3)"]
        direction TB
        ESC["escena 1.5 + TB3 (MjSpec)"]
        LDS["LDS"]
        ODO["encoders → OdometriaRuedas"]
        RAS["rasterizar() → OccupancyGrid"]
        RUE["ctrl = ruedas_desde_twist(v, ω)"]
    end
    subgraph EN["EasyNav (system_main)"]
        direction TB
        SEN["sensors_node"]
        LOC["localizer (AMCL)<br>map → odom"]
        MAP["maps_manager<br>costmap = mapa + láser + inflado"]
        PLA["planner (A*)<br>camino al waypoint actual"]
        CON["controller<br>Regulated Pure Pursuit"]
        SEN -->|"puntos"| LOC
        SEN -->|"puntos"| MAP
        MAP -->|"map.base"| LOC
        MAP --> PLA
        LOC --> PLA
        PLA --> CON
    end
    LDS -->|"/scan"| SEN
    ODO -->|"/odom y TF odom → base_footprint"| LOC
    RAS -->|"incoming_map"| MAP
    CON -->|"cmd_vel_stamped"| RUE
    NW["navegar_waypoints<br>(GoalManagerClient)"] -->|"/easynav_control"| PLA
```
- **Marcos**:
  - `map` = mundo de MuJoCo.
  - `odom` = pose inicial del robot. Su posición en `map` la estima el AMCL.
  - `base_footprint`/`base_link` = el robot.
  - `base_scan` = el LDS.
- **Odometría con deriva, como en un robot real**: se integra a partir de los encoders, no de la pose verdadera. El AMCL corrige la deriva con el láser y el mapa.
- **Por qué importa cómo se rasteriza el mapa.** El AMCL de EasyNav puntúa cada partícula por la fracción de puntos del láser que caen en celdas `LETHAL`. Un impacto está **en la superficie** del obstáculo.
  - Si una celda solo se marca ocupada cuando su centro está dentro del obstáculo, la mitad de los impactos caen en celdas libres.
  - Entonces el filtro prefiere una pose desplazada que "mete" los puntos en las paredes. Con el robot parado se medía un sesgo de **0.11 m**.
  - Con la dilatación de media celda, el error baja a **0.02 m** ([FAQ #36](../../docs/FAQ.md)).

## Tests
```bash
colcon test --base-paths src/mujoco_tutorial --packages-select ex_5_3_turtlebot_easynav
colcon test-result --test-result-base build/ex_5_3_turtlebot_easynav --verbose
```
| Test | Qué verifica |
|---|---|
| `test_unit_cinematica.py` | (v, ω) → ruedas → (v, ω) con error < 1e-12. La saturación conserva la curvatura. Odometría en recta exacta y en arco frente a la solución analítica (< 1e-6 m). Cuaterniones |
| `test_unit_mundo.py` (sin ROS) | TB3 original: relación de rodadura < 0.85; adaptado: > 0.97. Inicio y meta libres en el mapa, y centro de cada obstáculo ocupado. Área ocupada = analítica ± 10 %. ≥ 99 % de los impactos del lidar caen en celdas ocupadas. Odometría frente a la verdad en 10 s de maniobra: < 2 cm y < 0.05 rad |
| `test_navegacion_launch.py` (headless, ~80 s) | `navegar_waypoints` termina con código 0 (EasyNav responde FINISHED). Pose real final a < 0.30 m de (2.3, 2.3). `/colisiones` = 0. Error medio del AMCL frente a `/pose_real` < 0.10 m |

## Problemas frecuentes
| Síntoma | Causa y solución |
|---|---|
| `package 'easynav_system' not found` | EasyNav no está compilado o falta `source install/setup.bash`. En `colcon test`, las dependencias deben estar declaradas como `test_depend` (lo están) |
| EasyNav: `No points to correct` continuamente y el robot navega solo con odometría | QoS: `/scan` publicado `BEST_EFFORT` y suscrito `RELIABLE` ([FAQ #35](../../docs/FAQ.md)) |
| El robot avanza menos de lo que mandan las ruedas | Modelo sin `adaptar_tb3` ([FAQ #34](../../docs/FAQ.md)) |
| El AMCL se queda desplazado unos centímetros | Mapa sin dilatar ([FAQ #36](../../docs/FAQ.md)) |
| `Failed to set Real Time (SCHED_FIFO…)` | Aviso de EasyNav sin permisos de tiempo real. Funciona con prioridad normal |
| Otra semilla y un waypoint cae dentro de un obstáculo | Elige waypoints libres: el mapa se ve en RViz (`/maps_manager_node/costmap/map`) |

## Para saber más
- [EasyNav](https://github.com/EasyNavigation/EasyNavigation), [easynav_plugins](https://github.com/EasyNavigation/easynav_plugins) y los [playgrounds](https://github.com/EasyNavigation/easynav_playgrounds), con más configuraciones (MPPI, Serest, mapas 3D…).
- [robotis_mujoco_menagerie](https://github.com/ROBOTIS-GIT/robotis_mujoco_menagerie) (Apache 2.0): modelos MJCF de ROBOTIS.
- [Contactos en MuJoCo](https://mujoco.readthedocs.io/en/stable/computation/index.html#contact): reglas de combinación de `condim`, `friction` y `priority`.
- Ejemplo [5.4](../ex_5_4_rosbag_analisis/): grabar esta navegación con rosbag2 y compararla con otra ejecución.
