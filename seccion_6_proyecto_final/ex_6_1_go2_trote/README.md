[← Volver a la Sección 6 – Proyecto final](../README.md)

# Ejemplo 6.1 – Proyecto final: cuadrúpedo Go2 trotando con /cmd_vel

> **Tipo de ejemplo:** paquete colcon `ament_cmake` en C++: una librería sin ROS (cinemática, marcha y controlador sobre MuJoCo) y dos nodos.

El Unitree Go2 de MuJoCo Menagerie **trota** siguiendo el mando de velocidad de `/cmd_vel`, como cualquier robot móvil de ROS 2. Se puede mover con `teleop_twist_keyboard`.

El controlador es la cadena clásica de la locomoción cinemática con patas:
1. un planificador de trote decide dónde va cada pie (heurística de Raibert para el apoyo);
2. una cinemática inversa analítica lo convierte en ángulos;
3. un PD articular con compensación de la gravedad lo convierte en pares para los motores.

El trote está adaptado de [gaitos](https://github.com/juanscelyg/gaitos) (`GaitController`, Apache 2.0).

Integra lo visto en el tutorial:
- `MjSpec` y Menagerie (1.5, 2.2);
- jacobianos (2.1);
- control articular y gravedad (2.3);
- un nodo simulador con `/clock`, `/joint_states`, `/odom` y TF (sección 3);
- el MJCF generado al compilar (5.1).

## Qué aprenderás
- La estructura de un controlador de locomoción: mando → realimentación de velocidad → plan de pies → IK → PD + compensación de gravedad.
- La marcha al trote: ciclo de apoyo y vuelo, pares diagonales, trayectoria cicloide del pie y heurística de Raibert.
- La IK analítica de una pata de 3 GDL (abducción + brazo 2R) y cómo verificarla contra la cinemática de MuJoCo.
- Compensación de la gravedad con el jacobiano del pie: τ = −Jᵀ F (`mj_jac`).
- A controlar actuadores `motor` (par) de MuJoCo directamente desde un nodo C++.

## Requisitos previos
- Ejemplos [2.1](../../seccion_2_robotica/ex_2_1_jacobianos/) (jacobianos), [2.3](../../seccion_2_robotica/ex_2_3_control_articular/) (PD y gravedad) y [3.1](../../seccion_3_rosbridge/ex_3_1_nodo_simulador/) (nodo simulador).
- El Go2 de `mujoco-menagerie` en la caché del venv. El MJCF se genera al compilar, como en el [5.1](../../seccion_5_ecosistema/ex_5_1_moveit_pick_place/).
- GLFW (`libglfw3-dev`) para el visor. Sin GLFW compila igual, pero sin ventana.

## Compilarlo
```bash
cd ~/mujoco_tutorial
source /opt/ros/rolling/setup.bash && source .venv/bin/activate
colcon build --base-paths src/mujoco_tutorial --packages-up-to ex_6_1_go2_trote
source install/setup.bash
```

## Ejecutarlo
```bash
ros2 launch ex_6_1_go2_trote go2.launch.py                       # visor; mandar desde otra terminal:
ros2 run teleop_twist_keyboard teleop_twist_keyboard             #   i = adelante, j/l = girar, k = parar
ros2 launch ex_6_1_go2_trote go2.launch.py paseo:=true           # paseo automático y evaluación
ros2 launch ex_6_1_go2_trote go2.launch.py visor:=false paseo:=true
```
`teleop_twist_keyboard` empieza a 0.5 m/s. Pulsa `x` un par de veces para bajar a ~0.4 (el máximo del controlador es 0.8 m/s).

## Salida esperada
Paseo reproducido a partir de `/joint_states` y `/odom` de una ejecución real (las marcas amarillas están cada metro):

![paseo](img/paseo.gif)

```
$ ros2 launch ex_6_1_go2_trote go2.launch.py visor:=false paseo:=true
[go2_sim]: Go2 cargado: 12 actuadores, 12 articulaciones, paso 0.002 s
[paseo]: Fase 'recto': vx = 0.4 m/s, wz = 0.0 rad/s, 6 s
[paseo]: Fase 'curva': vx = 0.2 m/s, wz = 0.6 rad/s, 6 s
[paseo]: Fase 'parado': vx = 0.0 m/s, wz = 0.0 rad/s, 2 s
[paseo]: recto   6.0 s: adelante 1.83 m, lado -0.00 m, v media 0.31 m/s, giro +0.01 rad
[paseo]: curva   6.0 s: adelante 0.35 m, lado +0.77 m, v media 0.14 m/s, giro +2.81 rad
[paseo]: parado  2.0 s: adelante 0.02 m, lado -0.00 m, v media 0.01 m/s, giro +0.14 rad
[paseo]: Altura mínima del cuerpo 0.274 m. Resultado: OK
```
- **recto**: 0.31 m/s de media en 6 s, incluido el arranque. El mando sube a 1 m/s² y el lazo de velocidad tarda ~1 s en compensar el deslizamiento. En régimen va a ~0.38 m/s.
- **curva**: 2.81 rad de 3.6 pedidos. El giro de un trote cinemático desliza más que el avance.
- **parado**: tras 0.3 s sin mando, cada pata se queda en el suelo en su siguiente apoyo y el robot se para.

## Estructura del ejemplo
```
ex_6_1_go2_trote/
├── CMakeLists.txt  package.xml
├── img/paseo.gif
├── scripts/generar_escena_go2.py          # MjSpec: Go2 de Menagerie + marcas en el suelo (al compilar)
├── include/ex_6_1_go2_trote/
│   ├── pata_ik.hpp                        # FK e IK analítica de una pata
│   ├── trote.hpp                          # planificador de trote (adaptado de gaitos), lazo PI
│   ├── controlador_go2.hpp                # controlador sobre MuJoCo
│   └── visor.hpp                          # visor GLFW opcional
├── src/
│   ├── pata_ik.cpp  trote.cpp  controlador_go2.cpp  visor.cpp
│   ├── go2_sim.cpp                        # nodo: física + controlador + /cmd_vel, /odom, /joint_states, TF
│   └── paseo.cpp                          # nodo: manda un recorrido y lo evalúa
├── launch/go2.launch.py
└── test/
    ├── test_unit_pata_ik.cpp  test_unit_trote.cpp
    ├── test_caminar.cpp                   # controlador en MuJoCo, sin ROS
    └── test_paseo.launch.py
```

## Recorrido por los componentes

### `scripts/generar_escena_go2.py`
Carga `scene.xml` del Go2 de la caché de `mujoco-menagerie` con `MjSpec`. Fija `meshdir` absoluto y añade marcas decorativas en el suelo (`contype=conaffinity=0`). Escribe un único XML que el nodo C++ carga sin saber dónde está la caché. `CMakeLists.txt` lo ejecuta con el Python del venv, como en el 5.1.

Del modelo de Menagerie interesa:
- 12 actuadores `motor` (par directo; ±23.7 N·m en cadera, ±45.4 N·m en rodilla);
- pies esféricos de 2.2 cm de radio con `condim=6` y `priority=1`;
- `cone="elliptic"` e `impratio="100"`.

### `pata_ik.hpp/.cpp` – cinemática de una pata
| Función | Descripción |
|---|---|
| `fk_pata(pata, q)` | pie = cadera + Rx(q1)·[(0, ±d, 0) + Ry(q2)·((0, 0, −L2) + Ry(q3)·(−lx, 0, −lz))], con la geometría de `go2.xml` (d = 0.0955, L2 = 0.213, pierna (0.002, 0.213)) |
| `ik_pata(pata, pie)` | **1. Abducción:** tras deshacer Rx(q1), el pie queda a y′ = ±d: q1 = α ± acos(d/r). Las dos soluciones dan z′ = ±h; vale la del pie por debajo. **2. Brazo 2R** en el plano sagital, con rodilla hacia atrás (q3 < 0), y corrección δ = atan2(lx, lz) porque la pierna no es recta |
| `lado`, `frente`, `posicion_cadera` | Signos y posición de cada cadera en el orden de Menagerie: FR, FL, RR, RL |

### `trote.hpp/.cpp` – planificador de trote
Adaptado de `GaitController` de gaitos (Apache 2.0): sin balanceo lateral ni orientación de pies, solo cuadrúpedos.

| Elemento | Descripción |
|---|---|
| `ParametrosTrote` | Periodo 0.36 s, apoyo 55 %, altura de paso 7 cm, cuerpo a 0.27 m sobre los pies, ganancia de Raibert 0.03 y desfases FR, FL, RR, RL = 0, ½, ½, 0 (pares diagonales). Son los valores del Go2 en gaitos |
| Fase | φ = (t/T + desfase) mod 1; apoyo si φ < 0.55 |
| Apoyo | El pie está quieto en el mundo: desde el cuerpo se mueve con −(v + ω × p) |
| Vuelo | Cicloide c(s) = s − sin(2πs)/2π (velocidad nula al despegar y al apoyar) desde el despegue hasta **p_td = Rz(ωT_ap/2)·p_nominal + v·T_ap/2 + k_r·(v_medida − v)**, con altura h·(1 − cos 2πs)/2 |
| Parada | Tras `tiempo_parada` sin mando, cada pata se congela al apoyar; con las cuatro congeladas, `andando()` = false |
| `LazoPI`, `limitar_tasa` | PI con saturación del integrador (se desvanece con el robot parado) y limitador de pendiente del mando |

La heurística de Raibert apoya el pie donde quedará bajo la cadera a mitad del apoyo. El término k_r·(v_medida − v) lo adelanta si el cuerpo va más rápido de lo planificado, para frenarlo.

### `controlador_go2.hpp/.cpp` – sobre MuJoCo
| Paso | Cómo |
|---|---|
| Índices | Joints `<pata>_{hip,thigh,calf}_joint`, actuadores `<pata>_{hip,thigh,calf}` y la esfera del pie en `<pata>_calf` (`mj_name2id`) |
| `colocar_de_pie` | `ik_pata` de los pies nominales y base a 0.27 + 0.022 m |
| 1. Mando | Limitado a (0.8, 0.4, 1.2) y a aceleraciones (1, 0.8, 2) |
| 2. Velocidad medida | Joint libre: `qvel[0:3]` en el mundo, pasado al cuerpo con Rᵀ (`xmat`); `qvel[5]` = ωz en el cuerpo. Es un estimador perfecto (la verdad del simulador) |
| 3. Realimentación | PI en vx, vy (kp 0.1, ki 2, máx. 0.6) y ωz (kp 0.2, ki 2, máx. 1): compensa el deslizamiento de un trote cinemático. Con un lazo más débil (ki 1, máx. 0.3) el robot iba al 63 % de lo pedido |
| 4. IK | `ik_pata` de cada pie planificado |
| 5. Par | PD: kp 60 / kd 3 en apoyo, 40 / 2 en vuelo. Más **compensación de gravedad** en las patas de apoyo: τ −= Jᵀ·(0, 0, m g / n_apoyo), con J de `mj_jac` en el centro del pie. Sin ella, el PD solo no sostiene el peso: el cuerpo baja 3 cm y apenas avanza |

### `go2_sim.cpp` – nodo
| Elemento | Descripción |
|---|---|
| Parámetros | `modelo` (MJCF instalado), `factor_tiempo_real` (1.0), `visor` (false), `timeout_mando` (0.5 s) |
| Hilo de simulación | `calcular` + `mj_step` cada 2 ms (500 Hz), con pasos enteros y `sleep_until` para ir a tiempo real |
| Publicaciones | `/clock` y `/joint_states` (12 articulaciones) a 100 Hz; `/odom` (verdad del simulador: pose y velocidad del cuerpo) y TF `odom → base` a 50 Hz |
| `/cmd_vel` | `geometry_msgs/Twist`: (linear.x, linear.y, angular.z). Se guarda con el instante simulado, compartido con un `std::atomic`. Si es más viejo que `timeout_mando`, el mando es 0 |
| Visor | `Visor` (GLFW, adaptado de `basic.cc` como en el 1.1) en el mismo hilo, con cámara `mjCAMERA_TRACKING` sobre el cuerpo, a ~30 Hz |

### `paseo.cpp` – nodo de evaluación
Publica a 50 Hz tres fases de mando (recto, curva, parado). Con `/odom` calcula, por fase, el avance y el desvío lateral en el marco inicial de la fase y el giro acumulado (suma de incrementos con `std::remainder`, sin saltos de ±π). Sale con 0 si:
- en *recto* avanza > 1.5 m y se desvía < 0.3 m;
- en *curva* gira > 2.5 rad;
- en *parado* acaba con |v| < 0.05 m/s;
- el cuerpo no baja de 0.2 m.

### `launch/go2.launch.py`
`go2_sim` con `visor` y `factor_tiempo_real`, y `paseo` si `paseo:=true` (a los 1 s). Al terminar el paseo se cierra todo (`OnProcessExit` → `Shutdown`).

## Cómo funciona por dentro
```mermaid
flowchart LR
    CV["/cmd_vel"] --> LIM["limitar"]
    LIM --> SUM(("+"))
    LIM --> PI["PI(v_mando − v_medida)"]
    PI --> SUM
    SUM --> TR["trote (Raibert)"]
    TR --> PIES["pies en el marco del cuerpo"]
    PIES --> IK["IK analítica de pata"]
    IK -->|"q*"| CT["ctrl = kp(q* − q) − kd q̇<br>− Jᵀ(0, 0, mg/n) en apoyo"]
    TR -->|"apoyo / vuelo"| CT
    CT --> MJ["MuJoCo"]
    MJ -->|"v_medida (joint libre)"| PI
```
```mermaid
gantt
    title Trote con T = 0.36 s y apoyo = 0.55 (dos ciclos, en rojo el apoyo)
    dateFormat x
    axisFormat %L ms
    section FR + RL
    apoyo :crit, 0, 198
    vuelo : 198, 360
    apoyo :crit, 360, 558
    vuelo : 558, 720
    section FL + RR
    apoyo :crit, 0, 18
    vuelo : 18, 180
    apoyo :crit, 180, 378
    vuelo : 378, 540
    apoyo :crit, 540, 720
```
- **Por qué compensar la gravedad.** En apoyo, las patas sostienen 15 kg. Con kp = 60 N·m/rad, un par de 10 N·m en la rodilla supone 0.17 rad de error: el cuerpo se hunde y los pies no llegan a donde dice el plan. La compensación aporta ese par de antemano y deja al PD solo el seguimiento.
- **Por qué hace falta el lazo de velocidad.** El trote es *cinemático*: supone que los pies de apoyo no deslizan. En la realidad (y en MuJoCo, con contactos blandos) deslizan algo, y el cuerpo avanza menos. El PI corrige la velocidad planificada con la medida, igual que en gaitos.
- **Limitaciones.**
  - Terreno llano y velocidades moderadas: sin control de la orientación del cuerpo ni de las fuerzas de contacto.
  - Las alternativas que lo superan son el control predictivo (MPC convexo, también en gaitos) y las políticas aprendidas (RL con MJX).

## Tests
```bash
colcon test --base-paths src/mujoco_tutorial --packages-select ex_6_1_go2_trote
colcon test-result --test-result-base build/ex_6_1_go2_trote --verbose
```
| Test | Qué verifica |
|---|---|
| `test_unit_pata_ik` | IK∘FK = identidad (< 1e-9 rad) en 2000 configuraciones con el pie bajo la cadera. `fk_pata` = posición de la esfera del pie en MuJoCo (< 1e-9 m) en 50 posturas de las 4 patas. Simetría izquierda/derecha |
| `test_unit_trote` | Pares diagonales sincronizados y 55 ± 1 % del ciclo en apoyo. El pie de apoyo retrocede exactamente −v·dt. El vuelo termina en el punto de Raibert (± 2 mm) con altura máxima de 7 cm (± 1 mm). Con mando nulo se para con las 4 patas en el suelo. PI saturado y limitador |
| `test_caminar` (MuJoCo, sin ROS) | Recto a 0.4 m/s, 8 s: > 2 m, desvío < 0.3 m, cuerpo > 0.22 m, inclinación < 0.2 rad. Curva (0.2 m/s, 0.6 rad/s), 6 s: giro > 2.5 rad. Quieto 3 s: deriva < 2 cm |
| `test_paseo.launch.py` (headless, ~20 s) | `paseo` sale con 0. En `/odom`: cuerpo siempre > 0.2 m y posición final a > 1.5 m del origen. `/joint_states` con 12 articulaciones a 100 ± 2 Hz |

## Problemas frecuentes
| Síntoma | Causa y solución |
|---|---|
| `No module named 'mujoco_menagerie'` al compilar | Compilar con el venv activado (`colcon`) |
| El robot se hunde y apenas avanza | Sin compensación de gravedad (`compensacion_gravedad = 0`) o ganancias bajas |
| Avanza mucho menos de lo pedido | Lazo de velocidad desactivado o saturado: `lazo_vx.max_integral` |
| `No se puede abrir el visor` | Sin GLFW al compilar (aviso de CMake) o sin pantalla: usar `visor:=false` |
| `OpenGL error 0x502 in or before mjr_makeContext` | Inofensivo ([FAQ #23](../../docs/FAQ.md)) |
| `teleop_twist_keyboard` no mueve el robot | Debe publicar `geometry_msgs/Twist` en `/cmd_vel` (por defecto lo hace; con `-p stamped:=true` publicaría `TwistStamped`) |

## Para saber más
- [gaitos](https://github.com/juanscelyg/gaitos): marco de locomoción con patas, del que se adapta el trote. Incluye MPC convexo, estimador de estado y marchas para bípedos.
- M. H. Raibert, *Legged Robots That Balance*, MIT Press, 1986: la heurística de colocación del pie.
- [MuJoCo Menagerie – Unitree Go2](https://github.com/google-deepmind/mujoco_menagerie/tree/main/unitree_go2) (BSD-3).
- [MJX](https://mujoco.readthedocs.io/en/stable/mjx.html) y [MuJoCo Playground](https://playground.mujoco.org/): locomoción aprendida por refuerzo en GPU.
