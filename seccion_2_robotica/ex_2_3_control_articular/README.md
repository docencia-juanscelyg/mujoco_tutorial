[← Volver a la Sección 2 – Robótica con MuJoCo (sin ROS)](../README.md)

# Ejemplo 2.3 – Control articular: PD, gravedad y par calculado

> **Tipo de ejemplo:** paquete colcon `ament_cmake` (C++).

Un brazo de dos grados de libertad en el plano vertical debe ir de la horizontal a q = (0.8, −0.6) rad. Se comparan tres leyes de control con **las mismas ganancias** (Kp = 100, Kd = 20, es decir ωn = 10 rad/s y ζ = 1):
- **PD**: la gravedad deja un error permanente.
- **PD + compensación de gravedad**: llega, pero con respuestas distintas en cada articulación por el acoplamiento.
- **Par calculado**: usa el modelo dinámico completo de MuJoCo y hace que cada articulación se comporte como un sistema de 2.º orden idéntico y desacoplado. Se establece justo cuando dice la teoría.

## Qué aprenderás
- La ecuación del movimiento M(q)q̈ + c(q, q̇) + g(q) = τ y dónde está cada término en MuJoCo: `mj_mulM`/`mj_fullM`, `qfrc_bias` y `qfrc_passive`.
- Por qué un PD deja error estacionario con gravedad y cómo lo elimina la compensación.
- El control por **par calculado** (*computed torque*), que linealiza y desacopla el robot.
- A medir sobreoscilación y tiempo de establecimiento, y a contrastarlos con la teoría.
- A dividir el paso con `mj_step1` / `mj_step2` para controlar con el estado actual.

## Requisitos previos
Ejemplos [1.3](../../seccion_1_fundamentos/ex_1_3_actuadores_sensores/) (actuadores motor, `qfrc_bias`) y [2.1](../ex_2_1_jacobianos/).

## Compilarlo
```bash
cd ~/mujoco_tutorial
source /opt/ros/rolling/setup.bash && source .venv/bin/activate
colcon build --base-paths src/mujoco_tutorial --packages-up-to ex_2_3_control_articular
source install/setup.bash
```

## Ejecutarlo
```bash
ros2 run ex_2_3_control_articular comparar_controladores
ros2 run ex_2_3_control_articular comparar_controladores --csv escalon   # escalon_pd.csv, _pdg, _pc
```

## Salida esperada
PD (izquierda) frente a par calculado (derecha) ante el mismo escalón. El PD se queda corto por la gravedad:

![comparar_controladores](img/comparar_controladores.gif)

```
Escalón q=(0.0, 0.0) → (0.8, -0.6) rad   Kp=100 Kd=20 (ωn=10, ζ=1)
controlador         sobreosc. (%)     establec. 2% (s)    error final (rad)
PD                 0.00 / 4.06         nunca / nunca       0.12530 / 0.02438
PD+gravedad        0.00 / 0.00         0.654 / 0.811       0.00000 / 0.00000
par calculado      0.00 / 0.00         0.585 / 0.584       0.00000 / 0.00000
(valores: hombro / codo; teoría con ζ=1: establecimiento = 5.83/ωn = 0.583 s)
```
- **PD**: el hombro se queda 0.125 rad (7°) por debajo, porque e = g(q)/Kp. El codo incluso sobreoscila por el acoplamiento.
- **PD + gravedad**: error nulo, pero cada articulación tarda distinto (0.65 y 0.81 s): la inercia «vista» por cada una es diferente.
- **Par calculado**: 0.585 s en ambas, la cifra teórica del sistema crítico.

## Estructura del ejemplo
```
ex_2_3_control_articular/
├── CMakeLists.txt  package.xml
├── img/comparar_controladores.gif
├── models/brazo_vertical.xml              # brazo de 2 GDL con gravedad y motores
├── include/ex_2_3_control_articular/control.hpp
├── src/
│   ├── control.cpp                        # leyes de control, escalón y métricas
│   └── comparar_controladores.cpp         # ejecutable
├── launch/comparar_controladores.launch.py
└── test/
    ├── test_unit_control.cpp
    └── test_comparar_controladores.launch.py
```

## Recorrido por los componentes

### `models/brazo_vertical.xml`
| Elemento | Significado |
|---|---|
| `<option timestep="0.001" integrator="implicitfast"/>` | Paso de 1 ms |
| `<joint axis="0 -1 0" damping="0.1" armature="0.01"/>` (default) | Eje −Y: un ángulo positivo **levanta** el brazo. `damping` y `armature` hacen el modelo más realista y forman parte de la dinámica |
| Cápsulas de 0.5 m (r = 4 cm) y 0.4 m (r = 3 cm), `density="1000"` | Unos 2.8 kg y 1.2 kg: la gravedad pide unos 15 N·m en el hombro |
| `<geom name="soporte" contype="0" conaffinity="0"/>` | Pieza solo visual. Sin esto, la caja **colisiona** con el brazo y falsea el control (ver *Problemas frecuentes*) |
| `<motor ctrlrange="-500 500"/>` | Par directo y amplio, para no saturar y comparar con la teoría |

### `include/.../control.hpp` y `src/control.cpp`
| Elemento | Descripción |
|---|---|
| `Controlador` | `PD`, `PDGravedad`, `ParCalculado` |
| `Ganancias` | `kp` = ωn² = 100 y `kd` = 2ζωn = 20 |
| `calcular_par(m, d, c, q_ref, g)` | **PD**: Kp·e − Kd·q̇. **PD + gravedad**: lo mismo + `qfrc_bias`. **Par calculado**: q̈* = Kp·e − Kd·q̇; `mj_mulM(m, d, τ, q̈*)` da M·q̈* sin construir la matriz; τ = M·q̈* + `qfrc_bias` − `qfrc_passive` |
| `simular_escalon(c, q0, q_ref, duracion, g, csv)` | Bucle `mj_step1` → `calcular_par` → `mj_step2`. Registra q(t) y calcula, por joint, la sobreoscilación (% del escalón), el establecimiento (último instante fuera de la banda del 2 %, ∞ si acaba fuera) y el error final |
| `Metricas` | Los tres valores por joint |

**`qfrc_bias`** contiene c(q, q̇) + g(q), es decir, Coriolis/centrífugas y gravedad. Compensarlo en el PD también cancela Coriolis; el nombre «PD + gravedad» se refiere al término dominante en reposo.

### `src/comparar_controladores.cpp`
Ejecuta los tres controladores ante el mismo escalón e imprime la tabla. Con `--csv prefijo` guarda t, q y τ de cada uno para dibujarlos.

## Cómo funciona por dentro

### Por qué el par calculado desacopla
```mermaid
flowchart LR
    REF["q*"] --> ERR["e = q* − q"]
    ERR --> PD["q̈* = Kp·e − Kd·q̇"]
    PD --> TAU["τ = M(q)·q̈* + c + g<br>(+ qfrc_passive)"]
    TAU --> ROB["Robot: M q̈ + c + g = τ"]
    ROB -->|"q, q̇"| ERR
    ROB -.-> RES["q̈ = q̈*<br>ë + Kd ė + Kp e = 0<br>(cada joint, desacoplada)"]
```
Si el modelo es exacto, el robot «desaparece» y queda un doble integrador por articulación. Por eso el ejemplo compensa también `qfrc_passive` (amortiguamiento de las joints) y calcula M y el bias en el estado **actual**.

### `mj_step` frente a `mj_step1` + `mj_step2`
```mermaid
sequenceDiagram
    participant C as Tu control
    participant M as MuJoCo
    Note over M: mj_step equivale a mj_step1 + mj_step2
    C->>M: mj_step1(m, d)
    M-->>C: M, qfrc_bias, qfrc_passive del estado actual
    C->>M: escribe ctrl
    C->>M: mj_step2(m, d)
    Note over M: fuerzas con ctrl y luego integrar
```
Con un solo `mj_step`, el controlador usaría el `qfrc_bias` del paso anterior. Con esta división, el par calculado pasa de establecerse en 0.620 / 0.741 s a hacerlo en 0.585 / 0.584 s. La documentación de MuJoCo indica que esta división no admite el integrador RK4.

## Tests
```bash
colcon test --base-paths src/mujoco_tutorial --packages-select ex_2_3_control_articular
colcon test-result --test-result-base build/ex_2_3_control_articular --verbose
```
| Test | Qué verifica |
|---|---|
| `test_unit_control` | PD: error final del hombro > 0.05 rad y nunca se establece. PD + gravedad: error < 1e-3 y establecimiento < 1 s. **Par calculado**: sobreoscilación < 0.5 %, establecimiento = 5.83/ωn ± 0.02 s en las dos joints, que además coinciden entre sí (± 0.01 s). Con ζ = 0.3, la sobreoscilación es la teórica exp(−πζ/√(1−ζ²)) = 37.2 % ± 1 |
| `test_comparar_controladores.launch.py` | La tabla del binario: PD «nunca», errores < 1e-3 y par calculado ≈ 0.583 s |

## Problemas frecuentes
| Síntoma | Causa y solución |
|---|---|
| El par calculado no converge o una articulación va al revés | Contactos inesperados: comprueba `d.ncon`. Aquí la caja del soporte tocaba el brazo; las geoms decorativas llevan `contype="0" conaffinity="0"` |
| El par calculado converge, pero no en el tiempo teórico | Bias del paso anterior (usa `mj_step1`/`mj_step2`) o términos sin compensar (`qfrc_passive`, `armature`, que ya va en M) |
| Error estacionario con PD | La gravedad. Compénsala o añade un término integral |

## Para saber más
- [MuJoCo: cálculo de la dinámica](https://mujoco.readthedocs.io/en/stable/computation/index.html) (`qfrc_bias`, `qfrc_passive`, `M`).
- [`mj_step1` / `mj_step2`](https://mujoco.readthedocs.io/en/stable/APIreference/APIfunctions.html#mj-step1).
- Siciliano et al., *Robotics*, cap. 8.5 (control por dinámica inversa).
