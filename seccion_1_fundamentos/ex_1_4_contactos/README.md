[← Volver a la Sección 1 – Fundamentos de MuJoCo](../README.md)

# Ejemplo 1.4 – Contactos, fricción e integradores [opcional]

> **Tipo de ejemplo:** Python **sin ROS**. Solo necesita el venv; ni colcon ni `source` de ROS.

Dos experimentos sobre las piezas que más influyen en el realismo de una simulación:
1. **Contacto con fricción.** Una caja en una rampa debe quedarse quieta si tan θ ≤ μ y deslizar con a = g·(sin θ − μ·cos θ) si no. Se comprueba la ley de Coulomb y se ve cómo el modelo de contacto (cono, `impratio`) evita que la caja «repte».
2. **Integradores.** El mismo péndulo con Euler, `implicit`, `implicitfast` y RK4 en tres situaciones. Ninguno gana en todas: RK4 es el más preciso, pero se vuelve inestable con fuerzas de amortiguamiento rígidas.

## Qué aprenderás
- Cómo modela MuJoCo el contacto: contacto blando, cono de fricción (`cone`) e `impratio`.
- Que la fricción efectiva es el **máximo** de las dos geoms en contacto.
- A colocar un cuerpo con `freejoint` (`qpos` = posición + cuaternión).
- A modificar un modelo **antes** de compilar con `MjSpec`, y por qué algunos campos de `MjModel` no se pueden cambiar después (`geom_sameframe`).
- Las diferencias entre integradores y cómo detecta MuJoCo una simulación inestable (`d.warning`, aviso `BADQACC`).

## Requisitos previos
Ejemplos [1.1](../ex_1_1_bucle_simulacion/) y [1.2](../ex_1_2_mjcf/).

## Ejecutarlo
```bash
source ~/mujoco_tutorial/.venv/bin/activate
cd ~/mujoco_tutorial/src/mujoco_tutorial/seccion_1_fundamentos/ex_1_4_contactos
python caja_rampa.py                                 # μ = 0.5, contacto "duro"
python caja_rampa.py --cono pyramidal --impratio 1   # contacto blando: repta
python caja_rampa.py --mu 0.3 --angulos 15 20
python caja_rampa.py --visor --angulo 30
python comparar_integradores.py
python comparar_integradores.py --dt 0.002
```

## Salida esperada
La caja soltada en la parte alta de una rampa de 20° (izquierda, por debajo del límite de 26.6°: no se mueve) y de 30° (derecha: desliza con a ≈ 0.66 m/s²). Es lo que se ve con `python caja_rampa.py --visor --angulo 20` y `--angulo 30`:

![caja_rampa](img/caja_rampa.gif)


```
$ python caja_rampa.py
μ=0.5  ángulo límite atan(μ)=26.57°  cono=elliptic  impratio=10.0
 θ (°)  desplaz. (mm)  a (m/s²)  a teoría  ¿desliza?
  10.0          0.142    0.0003    0.0000         no
  20.0          0.167    0.0003    0.0000         no
  25.6          0.301    0.0006    0.0000         no
  27.6        101.424    0.2028    0.1981         sí
  30.0        329.303    0.6586    0.6571         sí
  40.0       1289.557    2.5791    2.5483         sí
```
Con `--cono pyramidal --impratio 1`, a 25.6° la caja avanza **6 mm** aunque no debería moverse: es el reptado.

```
$ python comparar_integradores.py
WARNING: Nan, Inf or huge value in QACC at DOF 0. The simulation is unstable. Time = 0.6700.
…
dt = 0.01 s, 30 s simulados, péndulo soltado a 60°
    escenario    integrador  ¿estable?   deriva E  θ final (rad)
 conservativo         Euler         sí    1.5e-02         0.9531
 conservativo      implicit         sí    1.5e-02         0.9531
 conservativo  implicitfast         sí    1.5e-02         0.9531
 conservativo           RK4         sí    1.0e-06         0.9459
  amortiguado         Euler         sí          -         0.4263
  amortiguado      implicit         sí          -         0.4263
  amortiguado  implicitfast         sí          -         0.4263
  amortiguado           RK4         NO          -         0.0000
 servo rígido         Euler         NO          -         0.0000
 servo rígido      implicit         sí          -         0.4263
 servo rígido  implicitfast         sí          -         0.4263
 servo rígido           RK4         NO          -         0.0000
```
Los `WARNING` los imprime MuJoCo cada vez que una simulación diverge. Es lo que el script quiere mostrar.

## Estructura del ejemplo
```
ex_1_4_contactos/
├── img/caja_rampa.gif              # salida esperada (README)
├── models/
│   ├── rampa.xml                   # rampa + caja con freejoint
│   └── pendulo_integradores.xml    # péndulo + servo de velocidad rígido (grupo 1)
├── caja_rampa.py                   # Coulomb: quieta o desliza
├── comparar_integradores.py        # 3 escenarios × 4 integradores
├── pytest.ini  COLCON_IGNORE
└── test/
    ├── test_unit_rampa.py
    ├── test_unit_integradores.py
    └── test_scripts.py
```

## Recorrido por los componentes

### `models/rampa.xml`
| Elemento | Significado |
|---|---|
| `<option cone="elliptic" impratio="10"/>` | Cono de fricción elíptico (más fiel a Coulomb que el piramidal por defecto). `impratio` > 1 hace la fricción más «dura» que el contacto normal |
| `<geom name="rampa" type="box" ... friction="0.5"/>` | Rampa horizontal en el XML; el script la inclina |
| `<freejoint/>` | 6 GDL. `qpos` = [x, y, z, qw, qx, qy, qz] (7 valores) y `qvel` tiene 6 |
| `friction="0.5"` en la caja | `friction` = [deslizamiento, torsión, rodadura]. En cada contacto MuJoCo usa el **máximo** de las dos geoms, así que ambas se ponen iguales |

### `caja_rampa.py`
| Función | Qué hace | Cómo |
|---|---|---|
| `rotacion_y(angulo)` | Cuaternión y matriz de −θ alrededor de Y: la rampa queda subiendo hacia +X | `mju_axisAngle2Quat` y `mju_quat2Mat`. Cuaterniones en orden [w, x, y, z] |
| `construir(angulo, mu, cono, impratio)` | Modelo con la rampa inclinada | `MjSpec.from_file`, `spec.geom("rampa").quat/.pos/.friction`, `spec.option.cone/impratio` y `spec.compile()` |
| `colocar_caja(modelo, datos, angulo)` | Apoya la caja girada como la rampa | `qpos[:3] = R·[0, 0, medio lado]`, `qpos[3:7] = quat` y `mj_forward` |
| `soltar_caja(...)` | Simula 1 s | Devuelve el desplazamiento y a = 2s/t² |
| `aceleracion_teorica(θ, μ)` | `max(0, g·(sin θ − μ cos θ))` | |
| `ver(...)` | Visor gestionado (`mujoco.viewer.launch`) con la rampa ya inclinada | |
| `main()` | Por defecto prueba ángulos a ±1° del límite atan μ | Opciones `--mu`, `--cono`, `--impratio`, `--angulos`, `--visor`, `--angulo` |

**¿Por qué `MjSpec` y no `m.geom_quat[...] = q`?** Cuando el marco de una geom coincide con el de su cuerpo al compilar, MuJoCo marca `geom_sameframe` y, por eficiencia, usa directamente la pose del cuerpo: después ignora `geom_pos` y `geom_quat`. Es el caso de la rampa (cuerpo mundo, sin rotación). Modificar el `MjSpec` y recompilar funciona siempre. El [ejemplo 1.5](../ex_1_5_mjspec/) trata `MjSpec` a fondo.

### `models/pendulo_integradores.xml`
| Elemento | Significado |
|---|---|
| `<flag energy="enable"/>` | MuJoCo calcula `d.energy` = [potencial, cinética] |
| `<velocity name="freno" kv="300" group="1"/>` | Servo de velocidad rígido. Con `ctrl` = 0 frena la bisagra con un par de −300·q̇ |

### `comparar_integradores.py`
| Elemento | Descripción |
|---|---|
| `INTEGRADORES` | Nombre → `mujoco.mjtIntegrator` |
| `preparar(escenario, integrador, dt)` | Modifica el `MjModel` **compilado**: `opt.integrator`, `opt.timestep`, `dof_damping[0]` y `opt.disableactuator`. Estos campos sí se pueden cambiar en tiempo de ejecución |
| `ejecutar(...)` | Simula y mide la deriva máxima de `d.energy.sum()`. Detecta la inestabilidad con `d.warning[mjWARN_BADQACC].number`: al divergir, MuJoCo avisa, cuenta el evento y reinicia el estado |
| `main()` | Tabla de 3 escenarios × 4 integradores. Opción `--dt` |

## Cómo funciona por dentro

### Contacto blando
MuJoCo no impone contactos rígidos. Resuelve un problema de optimización en el que cada contacto se comporta como un muelle-amortiguador muy rígido (`solref`, `solimp`). Esto lo hace robusto y diferenciable, pero permite pequeñas penetraciones y que la fricción ceda un poco: el **reptado**.

```mermaid
flowchart LR
    P["Penetración y velocidad<br>en cada contacto"] --> MS["Muelle-amortiguador rígido<br>solref, solimp"]
    CONO["Cono de fricción<br>pyramidal o elliptic, impratio"] --> OPT
    MS --> OPT["Optimización convexa<br>con todos los contactos a la vez"]
    OPT --> F["Fuerzas de contacto"]
    F --> EF["Efectos: pequeña penetración<br>y reptado de la fricción"]
```

| Parámetro | Efecto |
|---|---|
| `cone="pyramidal"` (por defecto) | Aproxima el cono de Coulomb con una pirámide: más barato, menos exacto |
| `cone="elliptic"` | Cono real de Coulomb |
| `impratio` | Cociente entre la impedancia de fricción y la normal. Subirlo (p. ej. a 10) reduce el reptado; suele combinarse con el cono elíptico |

### Integradores

```mermaid
flowchart TD
    Q{"¿Fuerzas rígidas que<br>dependen de la velocidad?"}
    Q -->|"no"| Q2{"¿Hay contactos?"}
    Q2 -->|"no: máxima precisión"| RK4["RK4"]
    Q2 -->|"sí"| EU["Euler (por defecto)"]
    Q -->|"solo el damping de las joints"| EU
    Q -->|"actuadores con kv, servos rígidos"| IF["implicitfast"]
    IF -->|"giros rápidos (Coriolis)"| IM["implicit"]
```

| Integrador | Qué hace | Bueno para |
|---|---|---|
| `Euler` | Euler semi-implícito, con el amortiguamiento **de las joints** implícito | Por defecto, rápido |
| `implicitfast` | Además trata implícitamente las fuerzas que dependen de la velocidad (actuadores con `kv`, etc.) | Robots con servos rígidos; buena opción general |
| `implicit` | Como `implicitfast`, más los términos de Coriolis | Sistemas con giros rápidos |
| `RK4` | Runge-Kutta de 4º orden, explícito | Máxima precisión sin contactos ni fuerzas rígidas |

Con `dt` = 10 ms, el amortiguamiento rígido (b = 300 frente a una inercia de 1 kg·m²) exige un método implícito: un método explícito como RK4 se vuelve inestable cuando dt·b/I es demasiado grande. Con el freno de `kv` = 300 pasa lo mismo, pero Euler solo trata implícito el `damping` de las joints, no el de los actuadores, así que también diverge.

## Tests
```bash
python -m pytest
```
| Test | Qué verifica |
|---|---|
| `test_unit_rampa.py` | Rotación ortonormal; a_teórica = 0 bajo el límite. A 10°, 20° y límite − 1°, desplazamiento **< 1 mm**. A 30° y 40°, aceleración con error **< 5 %**. Contacto blando: > 3 mm de reptado y más de 10 veces el contacto duro |
| `test_unit_integradores.py` | RK4: deriva de energía < 1e-5; Euler > 1e-3. Amortiguado: solo RK4 diverge. Servo rígido: solo `implicit` e `implicitfast` son estables |
| `test_scripts.py` | La tabla de la rampa a 20° (no desliza, < 1 mm) y 35° (desliza, a ±5 %). La tabla de integradores marca exactamente los tres casos inestables |

## Problemas frecuentes
| Síntoma | Causa y solución |
|---|---|
| Cambio `m.geom_pos` o `m.geom_quat` y no pasa nada | `geom_sameframe`: modifica el `MjSpec` y recompila ([FAQ](../../docs/FAQ.md)) |
| Objetos que deberían estar quietos se deslizan poco a poco | Contacto blando. Usa `cone="elliptic"` con `impratio` alto, o un `dt` menor |
| `WARNING: Nan, Inf or huge value in QACC` | Simulación inestable. Usa `implicitfast` o reduce `dt` |
| La fricción no cambia al tocar una sola geom | Se usa el máximo de las dos geoms en contacto |

## Para saber más
- [MuJoCo: modelo de contacto](https://mujoco.readthedocs.io/en/stable/computation/index.html#contact) y [parámetros del solver](https://mujoco.readthedocs.io/en/stable/modeling.html#solver-parameters).
- [MuJoCo: integradores](https://mujoco.readthedocs.io/en/stable/computation/index.html#numerical-integration).
- [MjSpec en Python](https://mujoco.readthedocs.io/en/stable/python.html#model-editing).
