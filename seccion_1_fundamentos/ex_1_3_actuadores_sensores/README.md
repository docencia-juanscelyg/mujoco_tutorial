[← Volver a la Sección 1 – Fundamentos de MuJoCo](../README.md)

# Ejemplo 1.3 – Actuadores y sensores con ruido

> **Tipo de ejemplo:** paquete colcon `ament_cmake` (C++).

Un eslabón cuelga de una bisagra y debe seguir una senoide. Hay que **moverlo**, con tres tipos de actuador de MuJoCo, y **saber dónde está**, con sensores imperfectos:
- encoder cuantizado;
- IMU con ruido y sesgo;
- tacómetro con ruido.

Las medidas brutas son malas, así que se **filtran**: un filtro complementario fusiona giroscopio y acelerómetro, y un paso bajo suaviza la velocidad. El programa imprime el error RMS de cada estimación frente al valor real que conoce MuJoCo.

## Qué aprenderás
- Los actuadores `motor`, `position` y `velocity`: qué significa `ctrl` en cada uno y cómo elegir uno con `opt.disableactuator`.
- Cómo leer `d->sensordata` con `sensor_adr`/`sensor_dim`, y que **MuJoCo no aplica `noise`**: hay que añadirlo uno mismo.
- Parámetros propios en el MJCF con `<custom><numeric>`.
- Modelos de sensor real: cuantización de encoder, ruido gaussiano y sesgo de giroscopio.
- Filtro complementario y filtro paso bajo, y el compromiso ruido–retraso al elegir su constante de tiempo.

## Requisitos previos
Ejemplos [1.1](../ex_1_1_bucle_simulacion/) (bucle) y [1.2](../ex_1_2_mjcf/) (MJCF), y la librería del [ejemplo 0.4](../../seccion_0_instalacion/ex_0_4_hola_mujoco/).

## Compilarlo
```bash
cd ~/mujoco_tutorial
source /opt/ros/rolling/setup.bash && source .venv/bin/activate
colcon build --base-paths src/mujoco_tutorial --packages-up-to ex_1_3_actuadores_sensores
source install/setup.bash
```

## Ejecutarlo
```bash
ros2 run ex_1_3_actuadores_sensores simular_sensores                       # motor + PD
ros2 run ex_1_3_actuadores_sensores simular_sensores --actuador posicion
ros2 run ex_1_3_actuadores_sensores simular_sensores --actuador velocidad
ros2 run ex_1_3_actuadores_sensores simular_sensores --tau-comp 2          # filtro demasiado lento
ros2 run ex_1_3_actuadores_sensores simular_sensores --csv senales.csv     # guardar señales
ros2 launch ex_1_3_actuadores_sensores simular_sensores.launch.py actuador:=velocidad
```
Opciones: `--actuador motor|posicion|velocidad`, `--duracion S`, `--semilla N`, `--tau-comp S`, `--tau-vel S` y `--csv FICHERO`.

## Salida esperada
Señales guardadas con `--csv` (10 s, actuador motor). Arriba, el ángulo estimado por cada sensor: el giróscopo integrado deriva y el complementario sigue al real. Abajo, 1 s de velocidad: la derivada del encoder salta entre 0 y valores enormes por la cuantización, y el paso bajo la suaviza:

![senales](img/senales.png)

```
actuador=motor  duración=10.0 s  semilla=1  tau_comp=0.1 s  tau_vel=0.02 s
seguimiento      RMS=0.0025 rad
-- ángulo (rad) --
encoder          RMS=0.00177
acelerometro     RMS=0.03100
giroscopio       RMS=0.17492
complementario   RMS=0.00355
-- velocidad (rad/s) --
vel_derivada     RMS=2.58006
vel_filtrada     RMS=0.14187
tacometro        RMS=0.05012
```
Cómo leerla:
- El **encoder** tiene exactamente el error teórico de cuantización: resolución/√12.
- El **giroscopio integrado** deriva por su sesgo.
- El **acelerómetro** es ruidoso.
- El **complementario** es unas 9 veces mejor que el acelerómetro solo.
- **Derivar** el encoder amplifica la cuantización (2.6 rad/s); el paso bajo lo reduce a 0.14.

Con los tres actuadores, el error de seguimiento es:

| `--actuador` | seguimiento RMS | Por qué |
|---|---|---|
| `motor` | 0.0025 rad | PD sobre las estimaciones más compensación de gravedad |
| `velocidad` | 0.013 rad | Servo de velocidad de MuJoCo más lazo de posición externo |
| `posicion` | 0.085 rad | Servo de posición sin compensar la gravedad: error estacionario y retraso |

## Estructura del ejemplo
```
ex_1_3_actuadores_sensores/
├── img/senales.png    # imagen de «Salida esperada»
├── CMakeLists.txt  package.xml
├── models/servo_imu.xml                 # eslabón, 3 actuadores, 5 sensores, <numeric>
├── include/ex_1_3_actuadores_sensores/
│   ├── filtros.hpp                      # cuantizar, inclinación, paso bajo, complementario, RMS
│   ├── sensores.hpp                     # ModeloSensores: lectura ideal y con ruido
│   ├── control.hpp                      # elegir actuador, referencia y mando
│   └── simulacion.hpp                   # Opciones, Resultados, simular()
├── src/
│   ├── filtros.cpp  sensores.cpp  control.cpp  simulacion.cpp
│   └── simular_sensores.cpp             # ejecutable: opciones y tabla
├── launch/simular_sensores.launch.py
└── test/
    ├── test_unit_filtros.cpp            # filtros con señales sintéticas
    ├── test_unit_simulacion.cpp         # criterios sobre la simulación completa
    └── test_simular_sensores.launch.py  # ejecuta el binario y lee la tabla
```

## Recorrido por los componentes

### `models/servo_imu.xml`
| Elemento | Significado |
|---|---|
| `<joint type="hinge" axis="0 1 0" damping="0.05" range="-2.5 2.5"/>` | Bisagra horizontal: la gravedad tira del eslabón |
| `<site name="imu"/>` en el origen del cuerpo | La IMU está **sobre el eje**: allí la aceleración lineal es nula y el acelerómetro mide solo la gravedad |
| `<motor ctrlrange="-10 10" group="0"/>` | `ctrl` = par (N·m). Satura a ±10 |
| `<position kp="100" dampratio="1" group="1"/>` | Servo interno: par = kp·(ctrl − q) − kv·q̇, con `ctrl` = ángulo deseado. `dampratio=1` calcula kv para amortiguamiento crítico |
| `<velocity kv="5" group="2"/>` | par = kv·(ctrl − q̇), con `ctrl` = velocidad deseada |
| `<jointpos name="encoder">`, `<jointvel name="tacometro" noise="0.05">` | Posición y velocidad articular |
| `<gyro site="imu" noise="0.02">`, `<accelerometer site="imu" noise="0.3">` | Velocidad angular y aceleración específica en el marco del site (3 valores cada uno) |
| `<actuatorfrc actuator="motor">` | Par que ejerce el motor |
| `<custom><numeric name="cuentas_encoder" data="1024"/>` | Parámetro propio: resolución del encoder |
| `<numeric name="sesgo_giroscopio" data="0.03"/>` | Parámetro propio: sesgo del giroscopio (rad/s) |

> **`noise` no lo aplica MuJoCo.** Solo se guarda en `m->sensor_noise`; `d->sensordata` siempre contiene el valor exacto. Es el programa quien añade el ruido.

### `include/.../filtros.hpp` y `src/filtros.cpp`
No dependen de MuJoCo, así que se pueden probar con señales sintéticas.

| Elemento | Descripción |
|---|---|
| `cuantizar(angulo, cuentas)` | Redondea a múltiplos de 2π/cuentas. El error es como mucho media cuenta |
| `inclinacion_acelerometro(ax, az)` | θ = atan2(−aₓ, a_z). En reposo, el acelerómetro inclinado θ alrededor de Y mide g·(−sin θ, 0, cos θ) |
| `FiltroPasoBajo(tau)` | y ← y + α·(x − y) con α = dt/(τ + dt). La primera muestra inicializa sin transitorio |
| `FiltroComplementario(tau)` | θ ← α·(θ + ω·dt) + (1 − α)·θ_acc con α = τ/(τ + dt). Arranca con la medida del acelerómetro |
| `rms_error(a, b)` | √(media de (a − b)²). Lanza excepción si los tamaños no coinciden |

### `include/.../sensores.hpp` y `src/sensores.cpp`
| Elemento | Descripción |
|---|---|
| `leer_numeric(m, nombre)` | `mj_name2id(m, mjOBJ_NUMERIC, …)` y `m->numeric_data[m->numeric_adr[id]]` |
| `ModeloSensores::buscar(m, nombre, dim)` | Localiza un sensor por nombre, comprueba `sensor_dim` y guarda su `sensor_adr` y su `sensor_noise` |
| Constructor | Busca los cinco sensores una sola vez, lee los dos `<numeric>` y siembra `std::mt19937` |
| `ideal(d)` | Copia de `d->sensordata`: `s[adr]` para sensores escalares y `s[adr + 1]` para la componente Y del giroscopio |
| `con_ruido(d)` | Encoder cuantizado; tacómetro y acelerómetro + N(0, σ); giroscopio + N(0, σ) + sesgo |

### `include/.../control.hpp` y `src/control.cpp`
| Elemento | Descripción |
|---|---|
| `enum class Actuador {Motor = 0, Posicion = 1, Velocidad = 2}` | El valor coincide con el `group` del MJCF |
| `seleccionar_actuador(m, a)` | `m->opt.disableactuator = 0b111 & ~(1 << grupo)`: bit a 1 = grupo desactivado. Un actuador desactivado no ejerce fuerza aunque tenga `ctrl` |
| `Referencia` | θ_ref = 0.8·sin(2π·0.5·t) y su derivada |
| `calcular_mando(...)` | **Motor**: `ctrl[0]` = Kp·e + Kd·ė + `qfrc_bias[0]`. `qfrc_bias` es la gravedad (y Coriolis) que calcula MuJoCo; se verá a fondo en el ejemplo 2.3. **Posición**: `ctrl[1]` = θ_ref. **Velocidad**: `ctrl[2]` = θ̇_ref + 10·(θ_ref − θ̂) |

Los servos `position` y `velocity` de MuJoCo usan internamente el estado **real**, no los sensores. Solo el modo `motor` cierra el lazo con las estimaciones, como haría un controlador real.

### `include/.../simulacion.hpp` y `src/simulacion.cpp`
`simular(op)` contiene el bucle completo. Por cada paso:

1. **Medir**: `sens.con_ruido(d)`, y `sens.ideal(d)` como referencia para evaluar.
2. **Estimar**:
   - θ_acc con el acelerómetro;
   - θ_gyro = ∑ω·dt;
   - θ_comp con el filtro complementario;
   - ω por diferencias del encoder, y luego filtrada.
3. **Controlar**: `calcular_mando` con el encoder y la velocidad filtrada.
4. **Registrar**: tras los primeros 0.5 s, que son el transitorio de los filtros, y en el CSV si se pidió.
5. **Avanzar**: `mj_step`, que además recalcula `sensordata`.

Al final calcula el RMS de cada estimación frente al valor real. `seleccionar_actuador` **modifica el modelo** (`m->opt`): por eso el `mjModel` no es `const` aquí.

### `src/simular_sensores.cpp`
Lee las opciones de la línea de órdenes (ignora `--ros-args` si se lanza desde un launch), llama a `simular` e imprime la tabla. Sale con 1 y un mensaje si una opción no es válida.

### `CMakeLists.txt` y `package.xml`
Siguen la plantilla del 0.4 y, como el 1.1, reutilizan `ex_0_4_hola_mujoco::ex_0_4_hola_mujoco_lib`. La librería agrupa cuatro ficheros fuente. Hay dos gtests y un launch test.

## Cómo funciona por dentro: fusionar dos sensores malos
```mermaid
flowchart LR
    G["giroscopio ω<br>fiable a corto plazo"] --> INT["θ anterior + ω·dt"]
    INT --> KA["× α<br>(alta frecuencia)"]
    A["acelerómetro<br>sin deriva"] --> AT["atan2(a)"]
    AT --> KB["× (1 − α)<br>(baja frecuencia)"]
    KA --> SUM(("+"))
    KB --> SUM
    SUM --> TH["θ estimado"]
    TH -.->|"realimentación"| INT
```
| τ del complementario | Error RMS | Qué domina |
|---|---|---|
| 2 s | 0.050 rad | El sesgo del giroscopio (error ≈ sesgo·τ) |
| 0.1 s | 0.0036 rad | Equilibrio |
| 0.02 s | 0.0050 rad | El ruido del acelerómetro |

Lo mismo ocurre con la velocidad. Con τ_vel = 0.002 s pasa demasiado ruido de cuantización (0.64 rad/s). Con 0.05 s el retraso es excesivo (0.27 rad/s) y el control empeora. Elegir constantes de tiempo es siempre ese compromiso.

## Tests
```bash
colcon test --base-paths src/mujoco_tutorial --packages-select ex_1_3_actuadores_sensores
colcon test-result --test-result-base build/ex_1_3_actuadores_sensores --verbose
```
| Test | Qué verifica |
|---|---|
| `test_unit_filtros` | Cuantización ≤ media cuenta. Inclinación exacta con medidas ideales. Paso bajo converge a un escalón (error < 1e-4 tras 10τ). Con un sesgo de 0.05 rad/s durante 20 s, el giroscopio integrado deriva 1 rad y el complementario se queda a sesgo·τ = 0.025 rad. RMS de casos conocidos |
| `test_unit_simulacion` | `disableactuator` = 0b101 y 0b110. RMS del encoder = resolución/√12 (±10 %). Complementario < acelerómetro/5 y < giroscopio/20. τ = 0.1 s mejor que 2 s y que 0.005 s. Velocidad filtrada < derivada/10. Seguimiento: motor < 0.01, velocidad < 0.03, posición < 0.15 rad y peor que el motor. Misma semilla → mismo resultado |
| `test_simular_sensores.launch.py` | El binario imprime 8 filas RMS, complementario < acelerómetro/5, velocidad filtrada < derivada/10 y seguimiento < 0.01 rad |

## Problemas frecuentes
| Síntoma | Causa y solución |
|---|---|
| Pongo `noise` en un sensor y `sensordata` sigue exacto | Es lo esperado: MuJoCo no aplica `noise`. Léelo de `m->sensor_noise` y añádelo tú |
| Dos actuadores en la misma joint «se pelean» | Sus fuerzas se suman. Desactiva los grupos que no uses con `opt.disableactuator` |
| El ángulo integrado del giroscopio se va alejando | Sesgo: fusiónalo con una referencia absoluta (acelerómetro o encoder) |
| La velocidad derivada del encoder es puro ruido | Cuantización / dt: filtra o usa un tacómetro |

## Para saber más
- [MuJoCo: actuadores](https://mujoco.readthedocs.io/en/stable/XMLreference.html#actuator) y [sensores](https://mujoco.readthedocs.io/en/stable/XMLreference.html#sensor).
- [MuJoCo: `opt.disableactuator`](https://mujoco.readthedocs.io/en/stable/APIreference/APItypes.html#mjoption) y grupos de actuadores.
- Filtro complementario: W. Higgins, *A comparison of complementary and Kalman filtering*, IEEE TAES, 1975.
