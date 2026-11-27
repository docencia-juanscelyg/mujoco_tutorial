[← Volver a la Sección 1 – Fundamentos de MuJoCo](../README.md)

# Ejemplo 1.2 – MJCF: un brazo de 2 GDL desde cero

> **Tipo de ejemplo:** Python **sin ROS**. Solo necesita el venv; ni colcon ni `source` de ROS.

MJCF es el formato XML de los modelos de MuJoCo. Este ejemplo escribe desde cero un brazo plano de dos grados de libertad. Usa los elementos que aparecen en cualquier modelo:
- cuerpos anidados, articulaciones con límites, geometrías;
- clases `<default>`, texturas y materiales;
- inercias calculadas y explícitas;
- *sites* y *keyframes*.

Dos scripts muestran qué ha entendido MuJoCo del XML. El primero inspecciona el `MjModel` compilado y compara las inercias con la fórmula analítica. El segundo calcula la cinemática directa y la valida contra la trigonometría.

## Qué aprenderás
- La estructura de un fichero MJCF y el papel de cada sección.
- A usar clases `<default>` y `childclass` para no repetir atributos.
- Cómo calcula MuJoCo masa e inercia a partir de la geometría y la densidad, y cómo imponerlas con `<inertial>`.
- Que `MjModel` es un conjunto de arrays planos (`body_*`, `jnt_*`, `geom_*`, `site_*`) indexados por id, y a navegarlos con `mj_name2id`.
- Que la cinemática directa no necesita simular: basta con `qpos` + `mj_kinematics`.

## Requisitos previos
[Ejemplo 1.1](../ex_1_1_bucle_simulacion/), para el bucle básico y la diferencia entre `MjModel` y `MjData`.

## Ejecutarlo
```bash
source ~/mujoco_tutorial/.venv/bin/activate
cd ~/mujoco_tutorial/src/mujoco_tutorial/seccion_1_fundamentos/ex_1_2_mjcf
python inspeccionar_modelo.py              # árbol, defaults, masas e inercias
python cinematica_directa.py               # MuJoCo vs fórmula
python cinematica_directa.py --visor       # animación
python -m mujoco.viewer --mjcf=models/brazo_2gdl.xml   # visor con física (sin actuadores: quieto)
```

## Salida esperada
`python cinematica_directa.py --visor`: los joints siguen senoides (cinemática pura, sin física) y el site rojo marca el efector:

![cinematica_directa](img/cinematica_directa.gif)


```
$ python inspeccionar_modelo.py
Modelo 'brazo_2gdl.xml': nbody=3 njnt=2 ngeom=4 nsite=1 nq=2 nv=2 nkey=1

== Árbol de cuerpos ==
cuerpo 'world'  pos=[0.0, 0.0, 0.0]
  geom  'suelo' plane size=[1.0, 1.0, 0.05] rgba=[0.8, 0.8, 0.8, 1.0]
  geom  'pedestal' cylinder size=[0.06, 0.05, 0.0] rgba=[0.3, 0.3, 0.3, 1.0]
  cuerpo 'eslabon1'  pos=[0.0, 0.0, 0.14]
    joint 'hombro' hinge eje=[0.0, 0.0, 1.0] [-2.60, +2.60] rad damping=0.5 armature=0.01
    geom  'eslabon1' capsule size=[0.03, 0.25, 0.0] rgba=[0.2, 0.45, 0.85, 1.0]
    cuerpo 'eslabon2'  pos=[0.5, 0.0, 0.0]
      joint 'codo' hinge eje=[0.0, 0.0, 1.0] [-2.40, +2.40] rad damping=0.5 armature=0.01
      …
== Masas e inercias ==
'eslabon1': masa=1.5268 kg  cdm=[0.25, 0.0, 0.0]  I_principales=[0.037516, 0.037516, 0.000677]  iquat=[0.707, 0.0, -0.707, 0.0]
'eslabon2': masa=0.8000 kg  cdm=[0.2, 0.0, 0.0]  I_principales=[0.0004, 0.012, 0.012]  iquat=[1.0, 0.0, 0.0, 0.0]

== eslabon1: MuJoCo frente a la fórmula de la cápsula ==
masa      MuJoCo=1.526814  fórmula=1.526814  error=0.0e+00
inercias  MuJoCo=[0.0006769, 0.037516, 0.037516]  fórmula=[0.0006769, 0.037516, 0.037516]  error máx=1.1e-19

$ python cinematica_directa.py
Longitudes leídas del modelo: L1=0.500 m  L2=0.400 m
home q=(+0.50, -0.80) rad → efector MuJoCo=[0.8209, 0.1215, 0.14]  fórmula=[0.8209, 0.1215]
Error máximo en una rejilla 25×25 de todo el rango: 3.33e-16 m
```

## Estructura del ejemplo
```
ex_1_2_mjcf/
├── img/cinematica_directa.gif      # salida esperada (README)
├── models/brazo_2gdl.xml       # el modelo, comentado sección a sección
├── modelo.py                   # carga, búsqueda por nombre y fórmulas de referencia
├── inspeccionar_modelo.py      # qué ha entendido MuJoCo del XML
├── cinematica_directa.py       # FK de MuJoCo vs analítica; animación
├── pytest.ini  COLCON_IGNORE
└── test/
    ├── test_unit_modelo.py     # defaults, límites, inercias
    ├── test_unit_cinematica.py # FK en casos conocidos y en una rejilla
    └── test_scripts.py         # ejecuta los dos scripts
```

## Recorrido por los componentes

### `models/brazo_2gdl.xml`
| Sección / elemento | Qué hace |
|---|---|
| `<compiler angle="radian" autolimits="true"/>` | Ángulos en radianes: por defecto MJCF usa **grados**, una fuente clásica de errores. Con `autolimits`, basta con escribir `range` para activar el límite |
| `<option timestep="0.002" gravity=…/>` | Opciones globales de simulación |
| `<default>` raíz | Atributos para todos los elementos (aquí, `rgba` gris de las geoms) |
| `<default class="brazo">` | Bisagra en Z, `damping=0.5`, `armature=0.01`; geom cápsula de r = 3 cm y `density=1000` |
| `<default class="eslabon1">`, `"eslabon2"` | Clases hijas de `brazo`: heredan todo y solo cambian el color |
| `<asset>`: `<texture builtin="checker">` y `<material texrepeat reflectance>` | Textura de cuadros generada por MuJoCo y material del suelo |
| `<geom name="pedestal">` en `<worldbody>` | Geometría fija del mundo |
| `<body name="eslabon1" pos="0 0 0.14" childclass="brazo">` | El cuerpo y **todos sus descendientes** usan la clase `brazo` si no dicen otra cosa |
| `<joint name="hombro" range="-2.6 2.6"/>` | Bisagra en el origen del cuerpo; el eje y el amortiguamiento vienen de la clase |
| `<geom fromto="0 0 0 0.5 0 0"/>` | Cápsula definida por sus dos extremos. Sin `<inertial>`, masa e inercia salen de la geometría |
| `<body name="eslabon2" pos="0.5 0 0">` | Anidado: su marco está en el extremo del eslabón 1. Así se forma la cadena cinemática |
| `<inertial pos mass diaginertia/>` | Masa e inercia **explícitas**: MuJoCo ignora las geoms para calcularlas |
| `<site name="efector">` | Punto de referencia sin física (efector, sensores, objetivos) |
| `<keyframe><key name="home" qpos="0.5 -0.8"/>` | Pose guardada; se aplica con `mj_resetDataKeyframe` |

### `modelo.py`
| Función | Descripción |
|---|---|
| `cargar_modelo(ruta)` | `MjModel.from_xml_path` |
| `id_de(modelo, tipo, nombre)` | `mj_name2id`, convirtiendo el `-1` de «no existe» en `KeyError`. Indexar un array con -1 daría el **último** elemento sin avisar |
| `masa_capsula(r, h, ρ)` | ρ·(π·r²·h + 4/3·π·r³) |
| `inercia_capsula(r, h, ρ)` | Cilindro más dos semiesferas trasladadas con Steiner (su centro de masas está a 3r/8 de la cara plana). Devuelve `(I_eje, I_perpendicular)` |
| `longitudes(modelo)` | L1 = \|`body_pos` de `eslabon2`\| y L2 = \|`site_pos` de `efector`\|: se leen del modelo, no se repiten a mano |
| `cinematica_analitica(q1, q2, L1, L2)` | x = L1·cos q1 + L2·cos(q1+q2); y = L1·sin q1 + L2·sin(q1+q2) |

### `inspeccionar_modelo.py`
| Función | Arrays de `MjModel` que usa |
|---|---|
| `arbol(modelo)` | `body_parentid` (profundidad), `body_pos`, `jnt_bodyid`, `jnt_type`, `jnt_axis`, `jnt_limited`/`jnt_range`, `dof_damping`/`dof_armature` (indexados con `jnt_dofadr`), `geom_bodyid`, `geom_type`, `geom_size`, `geom_rgba`, `site_bodyid`, `site_pos` |
| `inercias(modelo)` | `body_mass`, `body_ipos` (centro de masas), `body_inertia` (momentos principales), `body_iquat` (orientación de los ejes principales) |
| `comprobar_capsula(modelo)` | Compara `eslabon1` con `masa_capsula` / `inercia_capsula`. Ordena los momentos: MuJoCo los da en sus ejes principales, y `iquat` = rotación de 90° en Y indica que el eje de la cápsula (X del cuerpo) es el tercer eje principal |
| `main()` | `--modelo` permite inspeccionar **cualquier** MJCF, p. ej. uno de Menagerie |

`geom_size` de una cápsula es `[radio, media_longitud, 0]`: MuJoCo guarda la **mitad** de la longitud.

### `cinematica_directa.py`
| Función | Descripción |
|---|---|
| `posicion_efector(modelo, datos, q1, q2)` | `datos.qpos[:] = [q1, q2]`, `mj_kinematics` y `datos.site_xpos[id]` |
| `error_maximo_rejilla(modelo, n)` | Recorre `jnt_range` de cada joint en n×n puntos y devuelve el peor error |
| `animar(modelo)` | Visor pasivo: escribe `qpos` con senoides y llama a `mj_forward` en cada fotograma, **sin** `mj_step` |

`mj_kinematics` solo calcula posiciones y orientaciones. `mj_forward` calcula todo lo que depende del estado (cinemática, fuerzas, aceleraciones) sin avanzar el tiempo. `mj_step` además integra.

## Cómo funciona por dentro: del XML a los arrays
```mermaid
flowchart LR
    subgraph XML["XML: árbol de elementos"]
        direction TB
        BD["body eslabon2<br>pos = 0.5 0 0"]
        J["joint codo"]
        IN["inertial mass = 0.8"]
        S["site efector"]
        BD --- J
        BD --- IN
        BD --- S
    end
    C["Compilador<br>defaults, inercias,<br>ángulos, aplanar el árbol"]
    subgraph MM["MjModel: arrays indexados por id"]
        direction TB
        A1["body_pos[2] = [0.5, 0, 0]<br>body_parentid[2] = 1<br>body_mass[2] = 0.8"]
        A2["jnt_bodyid[1] = 2"]
        A3["site_bodyid[0] = 2<br>site_pos[0] = [0.4, 0, 0]"]
    end
    XML --> C
    C --> MM
    MM -->|"+ qpos: mj_kinematics"| DD["MjData: xpos, site_xpos<br>(posiciones globales)"]
```
El compilador aplica los defaults, calcula las inercias, convierte los ángulos y aplana el árbol. Después de compilar no hay «objetos», solo arrays. Las posiciones **globales**, como `xpos` o `site_xpos`, no están en el modelo: dependen de `qpos` y viven en `MjData`.

## Tests
```bash
python -m pytest
```
| Test | Qué verifica |
|---|---|
| `test_unit_modelo.py` | Tamaños (`nbody` = 3, `nq` = 2…); `damping`, `armature` y eje heredados de la clase; límites en radianes; masa e inercia del eslabón 1 = fórmula (error relativo < 1e-9); el `<inertial>` del eslabón 2 manda sobre su geom; `id_de` con nombre inexistente lanza `KeyError` |
| `test_unit_cinematica.py` | L1 = 0.5 y L2 = 0.4 leídas del modelo; brazo estirado en (0.9, 0, 0.14); fórmula en casos de 90°; rejilla 15×15 con error < 1e-12 m |
| `test_scripts.py` | Los dos scripts terminan con 0 y sus errores impresos son < 1e-9 y < 1e-12 |

## Problemas frecuentes
| Síntoma | Causa y solución |
|---|---|
| Los límites o ángulos parecen 57 veces mayores | Falta `<compiler angle="radian"/>`: MJCF usa grados por defecto |
| `mass and inertia of moving bodies must be larger than mjMINVAL` | Un cuerpo móvil sin geoms con masa ni `<inertial>` |
| El brazo no se mueve en `python -m mujoco.viewer` | No tiene actuadores, y en el plano horizontal la gravedad no lo mueve. Puedes empujarlo con doble clic sobre un eslabón + Ctrl + arrastrar. Los actuadores llegan en el ejemplo 1.3 |
| Un array indexado con un nombre mal escrito da un valor «raro» | `mj_name2id` devolvió -1 → último elemento. Usa `id_de` |

## Para saber más
- [Referencia de MJCF](https://mujoco.readthedocs.io/en/stable/XMLreference.html): `default`, `body`, `joint`, `geom`, `inertial`, `site`, `keyframe`.
- [Modelado en MuJoCo](https://mujoco.readthedocs.io/en/stable/modeling.html): clases por defecto e inercias calculadas.
- [`mjModel`](https://mujoco.readthedocs.io/en/stable/APIreference/APItypes.html#mjmodel): descripción de cada array.
