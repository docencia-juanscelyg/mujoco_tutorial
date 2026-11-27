[← Volver a la Sección 2 – Robótica con MuJoCo (sin ROS)](../README.md)

# Ejemplo 2.4 – Control en espacio operacional: empujar una pared [opcional]

> **Tipo de ejemplo:** Python **sin ROS**. Solo necesita el venv; ni colcon ni `source` de ROS.

El brazo del ejemplo 2.3 debe **empujar una pared con 10 N** mientras sube y baja 10 cm a lo largo de ella. No se puede hacer con un control articular: hay que mandar en el espacio de la tarea, fuerza en la dirección normal y posición en la tangencial. Es el **control en espacio operacional** (OSC) de Khatib, con un esquema híbrido fuerza/posición.

## Qué aprenderás
- La masa aparente del efector Λ = (J M⁻¹ Jᵀ)⁻¹ y cómo convierte aceleraciones de la tarea en fuerzas.
- A mapear fuerzas del efector a pares: τ = Jᵀ·F + compensación de la dinámica.
- Control híbrido: fuerza en una dirección y posición en otra.
- A medir fuerzas de contacto con un sensor `<touch>`.
- El efecto de la fricción: *stick-slip* y su compensación.

## Requisitos previos
Ejemplos [2.1](../ex_2_1_jacobianos/) (jacobianos) y [2.3](../ex_2_3_control_articular/) (dinámica, `mj_step1`/`mj_step2`).

## Ejecutarlo
```bash
source ~/mujoco_tutorial/.venv/bin/activate
cd ~/mujoco_tutorial/src/mujoco_tutorial/seccion_2_robotica/ex_2_4_espacio_operacional
python empujar_pared.py                          # pared sin fricción
python empujar_pared.py --friccion 0.1           # con fricción
python empujar_pared.py --friccion 0.1 --compensar
python empujar_pared.py --visor
```

## Salida esperada
Aproximación, contacto con 10 N y movimiento a lo largo de la pared (la flecha roja es la fuerza de contacto):

![empujar_pared](img/empujar_pared.gif)

```
$ python empujar_pared.py
Fuerza objetivo 10.0 N, μ=0.0; métricas desde t = 4 s
fuerza: media=10.000 N  std=0.003 N  [10.00, 10.01] N
posición a lo largo de la pared: error máximo=0.21 mm

$ python empujar_pared.py --friccion 0.1
fuerza: media=10.000 N  std=2.877 N  [0.00, 12.82] N
posición a lo largo de la pared: error máximo=2.23 mm

$ python empujar_pared.py --friccion 0.1 --compensar
fuerza: media=9.997 N  std=2.901 N  [0.00, 13.51] N
posición a lo largo de la pared: error máximo=0.29 mm
```
- **Sin fricción**: fuerza constante a ±3 mN y seguimiento a 0.2 mm.
- **Con fricción**: la media se mantiene, pero la fuerza oscila entre 0 y 13 N. Es *stick-slip*: la punta se pega a la pared y se suelta.
- **Compensando** μ·N en Z, el seguimiento vuelve a 0.3 mm; la vibración de la fuerza sigue ahí.

## Estructura del ejemplo
```
ex_2_4_espacio_operacional/
├── img/empujar_pared.gif
├── models/brazo_pared.xml       # brazo 2 GDL + pared + sensor touch
├── empujar_pared.py             # OSC híbrido fuerza/posición
├── pytest.ini  COLCON_IGNORE
└── test/test_empujar_pared.py
```

## Recorrido por los componentes

### `models/brazo_pared.xml`
| Elemento | Significado |
|---|---|
| `<default><geom contype="0" conaffinity="0"/>` | Por defecto nada colisiona; solo `pared` y `punta` lo activan. Así se evitan contactos espurios como el del ejemplo 2.3 |
| `<geom name="pared" type="box" pos="0.72 0 0" condim="1"/>` | Cara en x = 0.70 m. `condim="1"`: contacto solo normal, sin fricción |
| `<geom name="punta" type="sphere" size="0.02" condim="1"/>` | Esfera que toca la pared |
| `<site name="efector" size="0.03"/>` + `<touch site="efector"/>` | El sensor `touch` suma la fuerza normal de los contactos **dentro del volumen del site**. Por eso el site es algo mayor que la esfera |
| `<option cone="elliptic" impratio="10"/>` | Modelo de fricción del ejemplo 1.4, para el caso con fricción |
| `<key name="inicio" qpos="0.6 -1.4"/>` | Postura de partida, frente a la pared |

### `empujar_pared.py`
| Elemento | Qué hace | Cómo |
|---|---|---|
| `cargar(friccion)` | Modelo con o sin fricción | Con `MjSpec`: `condim = 3` y `friction[0] = μ` en `pared` y `punta` |
| `referencia_z(t)` | (z*, ż*, z̈*) | 0 hasta 2 s; después 0.1·sin(2π·0.25·(t − 2)) |
| `ControladorOSC.calcular(...)` | Calcula `ctrl` | (1) `mj_jacSite` → J (filas X y Z). (2) `mj_solveM` resuelve M·X = Jᵀ → Λ = (J M⁻¹ Jᵀ)⁻¹. (3) **Aproximación** (t < 1 s): F = Λ·[Kp(x* − x) − Kd·ẋ]. (4) **Contacto**: a_z = z̈* + Kp(z* − z) + Kd(ż* − ż); F = Λ·[−Dx·ẋ, a_z] + [F* + Ki∫(F* − F_med), 0]. (5) Opcional: F_z += μ·F_med·tanh(ż*/0.01). (6) τ = Jᵀ·F + `qfrc_bias` − `qfrc_passive` |
| `simular(friccion, compensar, segundos, con_visor)` | Bucle `mj_step1` → controlador → `mj_step2` | Mide fuerza (`sensordata[0]`) y error en Z desde t = 4 s. Con visor, sincroniza cada ~17 ms |
| `main()` | Opciones `--friccion`, `--compensar`, `--visor` | |

**¿Por qué el término Λ·[−Dx·ẋ, a_z] y no Λ_zz·a_z solo?** Λ no es diagonal: mover el efector en Z también exige fuerza en X. Usar Λ completa reparte bien el esfuerzo. La fuerza deseada en X se suma **fuera** de Λ, porque ya es una fuerza.

## Cómo funciona por dentro
```mermaid
flowchart LR
    subgraph TAREA["Espacio de la tarea"]
        REFZ["z*, ż*, z̈*"] --> AZ["a_z = z̈* + Kp e + Kd ė"]
        FREF["F* = 10 N"] --> EF["e_F = F* − F_touch"]
        AZ --> LAM["Λ·[−Dx ẋ, a_z]"]
        EF --> FF["[F* + Ki∫e_F, 0]"]
        LAM --> SUMF(("+"))
        FF --> SUMF
    end
    SUMF -->|"F"| TAU["τ = Jᵀ F + qfrc_bias − qfrc_passive"]
    TAU --> MOT["motores"]
    MOT --> MJ["MuJoCo"]
    MJ -->|"touch"| EF
    MJ -->|"q, q̇"| AZ
```
**Stick-slip.** Con fricción de Coulomb, la fuerza tangencial que hace falta para deslizar depende de la normal (μ·N). Cuando el seguimiento en Z frena la punta, esta se queda pegada, la fuerza tangencial se acumula, se suelta de golpe y la normal salta. Compensar μ·N en la dirección del movimiento arregla la posición, pero eliminar la vibración de la fuerza requiere más: menos ganancia, filtrado del sensor o control de impedancia.

## Tests
```bash
python -m pytest
```
| Test | Qué verifica |
|---|---|
| `test_lambda_es_la_masa_aparente` | Aplicar F = Λ·a en el efector produce exactamente la aceleración a (J·q̈ = a) |
| `test_friccion_activa_condim` | Sin fricción `condim` = 1; con `cargar(0.2)`, `condim` = 3 y μ = 0.2 |
| `test_sin_friccion_fuerza_y_posicion` | Fuerza media 10 N ± 5 %, desviación < 0.1 N, error en Z < 1 mm |
| `test_con_friccion_...` | Con μ = 0.1 la media sigue a ±5 % pero la desviación supera 1 N. Compensar divide al menos por 3 el error en Z |
| `test_script` | El script imprime una fuerza media de 10 N ± 0.5 |

## Problemas frecuentes
| Síntoma | Causa y solución |
|---|---|
| `mj_solveM(): incompatible function arguments` | Los arrays deben ser contiguos: `np.ascontiguousarray` y nada de `.T` como argumento de salida |
| La fuerza cambia con `condim="1"` en una sola geom | MuJoCo usa el `condim` **mayor** de las dos geoms: ponlo en ambas |
| El sensor `touch` marca 0 en contacto | El contacto queda fuera del volumen del site: agrándalo |
| La fuerza vibra al deslizar | *Stick-slip*. Ver *Cómo funciona por dentro* |

## Para saber más
- O. Khatib, *A unified approach for motion and force control of robot manipulators: the operational space formulation*, IEEE J. Robotics and Automation, 1987.
- [kevinzakka/mjctrl](https://github.com/kevinzakka/mjctrl): implementación mínima de OSC con MuJoCo.
- [MuJoCo: sensor `touch`](https://mujoco.readthedocs.io/en/stable/XMLreference.html#sensor-touch) y [`mj_solveM`](https://mujoco.readthedocs.io/en/stable/APIreference/APIfunctions.html#mj-solvem).
