[← Volver a la Sección 1 – Fundamentos de MuJoCo](../README.md)

# Ejemplo 1.5 – MjSpec: generador de escenas aleatorias

> **Tipo de ejemplo:** Python **sin ROS**. Solo necesita el venv; ni colcon ni `source` de ROS.

Cuando un modelo depende de parámetros (número de obstáculos, tamaños, posiciones al azar), escribir XML a mano no sirve. `MjSpec` es la representación **editable** de un modelo: se construye desde código y se compila a `MjModel`.

Este ejemplo genera recintos con obstáculos aleatorios que cumplen reglas de separación, verifica la separación con el propio MuJoCo y acopla un robot diferencial con `MjSpec.attach`. Es reproducible con una semilla y se reutilizará en la sección 5 con el TurtleBot3 y EasyNav.

## Qué aprenderás
- A construir un modelo completo con `MjSpec`: texturas, materiales, luces, cámaras, geoms y sites.
- A exportar el resultado a MJCF (`to_xml`) y a reutilizarlo como cualquier modelo.
- A **componer** modelos: acoplar un robot de otro fichero con `attach`, un prefijo y un marco.
- A muestrear con reglas (muestreo con rechazo) de forma **reproducible**.
- A medir distancias reales entre geoms con `mj_geomDistance`.

## Requisitos previos
Ejemplos [1.2](../ex_1_2_mjcf/) (MJCF) y [1.4](../ex_1_4_contactos/), que introduce `MjSpec` y explica por qué se usa `implicitfast` con servos rígidos.

## Ejecutarlo
```bash
source ~/mujoco_tutorial/.venv/bin/activate
cd ~/mujoco_tutorial/src/mujoco_tutorial/seccion_1_fundamentos/ex_1_5_mjspec
python generador_escenas.py --semilla 3 --visor
python generador_escenas.py --semilla 3 --robot --visor          # con el robot en el inicio
python generador_escenas.py --semilla 7 --obstaculos 20 --salida escena.xml
python -m mujoco.viewer --mjcf=escena.xml                         # el MJCF exportado
```
En el visor, la cámara `cenital` se elige en el panel izquierdo (*Rendering → Camera*).

## Salida esperada
`python generador_escenas.py --semilla 3 --robot --visor`. En el visor, el robot se mueve con los deslizadores del panel *Control*, que escriben `ctrl` de cada rueda. En el GIF, ambas ruedas van a 8 rad/s durante 3 s y luego a [4, 9] rad/s, en curva:

![generador_escenas](img/generador_escenas.gif)


```
$ python generador_escenas.py --semilla 3 --robot --salida escena.xml
semilla=3  obstáculos=12  ngeom=21  nbody=4  nu=2
distancia mínima entre obstáculos (MuJoCo): 0.501 m (holgura pedida 0.35 m)
MJCF guardado en escena.xml
```
## Estructura del ejemplo
```
ex_1_5_mjspec/
├── models/robot_diferencial.xml   # robot que se acopla a las escenas
├── generador_escenas.py           # muestreo + MjSpec + attach + verificación
├── img/generador_escenas.gif      # salida esperada (README)
├── pytest.ini  COLCON_IGNORE
└── test/
    ├── test_unit_generador.py
    └── test_scripts.py
```

## Recorrido por los componentes

### `models/robot_diferencial.xml`
| Elemento | Significado |
|---|---|
| `<body name="chasis" pos="0 0 0.06"><freejoint/>` | Cuerpo libre que se apoya en el suelo |
| `<geom name="rueda_loca" friction="0 0 0"/>` | Esfera de apoyo sin fricción: evita que el robot cabecee |
| `<body name="rueda_izq" quat="0.707 -0.707 0 0">` | Cilindro girado 90° en X para que su eje (Z local) apunte en Y |
| `<velocity kv="1" ctrlrange="-10 10"/>` | `ctrl` = velocidad de cada rueda en rad/s. Con ruedas de poca inercia, `kv` es rígido: por eso la escena usa `implicitfast` |

Es un MJCF completo: se puede abrir solo con `python -m mujoco.viewer --mjcf=models/robot_diferencial.xml`.

### `generador_escenas.py` – 1. Muestreo (sin MuJoCo)
| Elemento | Descripción |
|---|---|
| `ConfigEscena` | `dataclass` con lado del recinto, nº de obstáculos, radios, altura, `holgura`, `inicio`/`meta`, `radio_libre` y `max_intentos` |
| `Obstaculo` | Centro, radio del círculo envolvente, `yaw` y tipo (`caja` / `cilindro`) |
| `es_valido(c, colocados, cfg)` | Tres reglas con círculos envolventes: dentro del recinto con holgura respecto a la pared; fuera de las zonas libres; a ≥ r₁ + r₂ + holgura de cada obstáculo ya colocado |
| `muestrear_obstaculos(cfg, semilla)` | Muestreo con rechazo usando `random.Random(semilla)`, un generador propio que no depende del estado global. Lanza `RuntimeError` si no caben |

### `generador_escenas.py` – 2. Construcción del `MjSpec`
| Llamada | Qué crea |
|---|---|
| `mujoco.MjSpec()`, `spec.modelname`, `spec.option.integrator` | Modelo vacío y opciones globales |
| `spec.add_texture(builtin=mjBUILTIN_CHECKER, ...)` | Textura de cuadros generada |
| `spec.add_material(...)` y `material.textures[mjTEXROLE_RGB] = "cuadros"` | Material del suelo con la textura como color, y materiales de obstáculos y paredes |
| `spec.worldbody.add_light / add_camera / add_geom` | Luz, cámara `cenital` (las cámaras miran hacia −Z de su marco) y suelo |
| Cuatro `add_geom(type=mjGEOM_BOX)` | Paredes |
| `add_geom(name=f"obstaculo_{i:02d}", ...)` | Obstáculos, geoms fijas del mundo. Una caja tiene semilado r/√2 para que su círculo envolvente mida r. Orientación `quat_yaw(yaw)` |
| `add_site(type=mjGEOM_CYLINDER, ...)` | Discos semitransparentes de `inicio` y `meta`: marcas sin física |

### `generador_escenas.py` – acoplamiento y verificación
| Función | Descripción |
|---|---|
| `acoplar_robot(spec, cfg)` | `spec.worldbody.add_frame(pos=inicio, quat=rumbo hacia la meta)` y `spec.attach(MjSpec.from_file(robot), prefix="robot_", frame=marco)`. Todos los nombres del robot quedan con prefijo (`robot_chasis`, `robot_rueda_izq`…) para no chocar con los de la escena |
| `generar(cfg, semilla, robot)` | Muestreo, construcción y, si se pide, robot |
| `distancia_minima_obstaculos(modelo)` | `mj_geomDistance(m, d, g1, g2, distmax, None)` entre cada par de obstáculos. Es la distancia **real** entre cajas y cilindros, no entre círculos. Los obstáculos no colisionan entre sí (son del mundo), pero se puede medir su distancia |
| `main()` | Opciones `--semilla`, `--obstaculos`, `--robot`, `--salida` (`spec.to_xml()`, que necesita haber compilado antes) y `--visor` |

## Cómo funciona por dentro: MjSpec frente a MjModel
```mermaid
flowchart LR
    XML["XML"] -->|"MjSpec.from_file"| SP["MjSpec<br>árbol de objetos editable"]
    CODE["código: MjSpec()"] --> SP
    SP -->|"add_body / add_geom / attach"| SP
    SP -->|"compile()"| MM["MjModel<br>arrays para simular"]
    SP -->|"to_xml()"| OUT["XML"]
```
| | `MjSpec` | `MjModel` |
|---|---|---|
| Qué es | Árbol de objetos (cuerpos, geoms…) con atributos | Arrays planos optimizados para simular |
| Se puede | Añadir y borrar elementos, cambiar cualquier atributo, componer modelos | Cambiar algunos valores numéricos (opciones, ganancias, fricción…) |
| No se puede | Simular | Añadir elementos. Algunos campos se ignoran tras compilar (`geom_sameframe`, ver 1.4) |

## Tests
```bash
python -m pytest
```
| Test | Qué verifica |
|---|---|
| `test_unit_generador.py` | Misma semilla → mismo MJCF; semillas distintas → MJCF distintos. Para 10 semillas, las tres reglas de colocación. Para 5 semillas, `mj_geomDistance` confirma separación ≥ holgura (0.35 m). 200 obstáculos → `RuntimeError`. El MJCF exportado se recarga con los mismos `ngeom`, `nbody` y `nu`. El robot se acopla en el inicio y, con ambas ruedas a 5 rad/s durante 1 s, avanza 0.1–0.25 m hacia la meta sin avisos de inestabilidad |
| `test_scripts.py` | El script con `--obstaculos 15 --robot --salida` termina con 0; distancia mínima ≥ 0.35 m; el fichero tiene 15 obstáculos y 2 actuadores |

## Problemas frecuentes
| Síntoma | Causa y solución |
|---|---|
| `RuntimeError: solo caben N de M obstáculos` | Demasiados obstáculos o holgura grande para el recinto: reduce `--obstaculos` |
| `to_xml()` falla | Hay que compilar el spec antes (`spec.compile()`) |
| Nombres repetidos al acoplar | Usa un `prefix` distinto para cada copia acoplada |
| El robot vibra o diverge | Servos de velocidad rígidos con ruedas ligeras: usa `implicitfast` (ver [1.4](../ex_1_4_contactos/)) |

## Para saber más
- [Edición de modelos (MjSpec)](https://mujoco.readthedocs.io/en/stable/programming/modeledit.html) y [en Python](https://mujoco.readthedocs.io/en/stable/python.html#model-editing).
- [`mj_geomDistance`](https://mujoco.readthedocs.io/en/stable/APIreference/APIfunctions.html#mj-geomdistance).
- Muestreo con rechazo y Poisson disk sampling, para distribuciones más uniformes.
