[← Volver a la Sección 0 – Instalación](../README.md)

# Ejemplo 0.3 – Entorno virtual Python con versiones fijadas

> **Tipo de ejemplo:** Python **sin ROS**. No es un paquete colcon y no necesita `source` de ROS: solo el entorno virtual. Es además la **plantilla** de todos los ejemplos Python sin ROS del tutorial (ver el final).

Aquí se crea el entorno virtual (venv) que usa todo el tutorial, se abre un robot de MuJoCo Menagerie y se comprueba algo crítico: la versión de MuJoCo de Python debe ser **la misma** que la de la librería C de `mujoco_vendor`.

## Qué aprenderás
- Por qué el venv del tutorial se crea con `--system-site-packages` y qué instala.
- Que hay **dos** copias de MuJoCo en el sistema y por qué deben coincidir.
- A cargar robots de MuJoCo Menagerie con el paquete pip `mujoco-menagerie`.
- La diferencia entre `MjModel` (modelo constante) y `MjData` (estado), y cómo simular sin ventana.
- A leer la versión de una librería C desde su cabecera (`mjVERSION_HEADER`).

## Requisitos previos
- [Ejemplo 0.1](../ex_0_1_requisitos/) en verde y [ejemplo 0.2](../ex_0_2_paquetes_apt/) instalado (aporta `mujoco_vendor`).
- `sudo apt install python3-venv`.

## Preparación: crear el venv (una vez)
```bash
bash ~/mujoco_tutorial/src/mujoco_tutorial/seccion_0_instalacion/ex_0_3_entorno_python/tools/crear_venv.sh ~/mujoco_tutorial
```

## Ejecutarlo
```bash
source ~/mujoco_tutorial/.venv/bin/activate
cd ~/mujoco_tutorial/src/mujoco_tutorial/seccion_0_instalacion/ex_0_3_entorno_python
python abrir_menagerie.py                      # visor con el Panda
python abrir_menagerie.py --headless 2000      # sin ventana
python comparar_versiones.py                   # ¿Python == C == versions.yaml?
```

## Salida esperada
Visor de `python abrir_menagerie.py`: el Panda en su pose `home`. En el visor la cámara se gira arrastrando con el ratón:

![abrir_menagerie](img/abrir_menagerie.gif)


```
$ python abrir_menagerie.py --headless 1000
python  : /home/<usuario>/mujoco_tutorial/.venv/bin/python  (venv)
mujoco  : 3.12.0  (/home/<usuario>/mujoco_tutorial/.venv/lib/python3.14/site-packages/mujoco/__init__.py)
robot   : franka_emika_panda  nq=9 nu=8  (/home/<usuario>/.cache/mujoco_menagerie/models/franka_emika_panda-…/scene.xml)
headless: 1000 pasos, t_final=2.000 s

$ python comparar_versiones.py
OK: MuJoCo 3.12.0 en Python, C (mujoco_vendor) y versions.yaml
```
Si en la línea `python` pone `NO es un venv`, no has activado el entorno virtual.

## Estructura del ejemplo
```
ex_0_3_entorno_python/
├── img/abrir_menagerie.gif         # salida esperada (README)
├── tools/crear_venv.sh     # crea ~/mujoco_tutorial/.venv con versions.yaml
├── abrir_menagerie.py             # abre un robot de Menagerie (visor o headless)
├── comparar_versiones.py          # compara MuJoCo pip / C / versions.yaml
├── versiones.py                   # lee ../../versions.yaml sin ROS
├── pytest.ini  COLCON_IGNORE
└── test/
    ├── test_unit_menagerie.py     # venv, simulación headless, versión pip
    ├── test_unit_versiones.py     # funciones de comparar_versiones.py
    └── test_comparar_versiones.py # ejecuta el script: real (OK) y cabecera falsa (ERROR)
```

## Recorrido por los componentes

### `tools/crear_venv.sh`
| Paso | Qué hace y por qué |
|---|---|
| Lee `versions.yaml` | Saca la sección `pip` (`mujoco`, `mink`, `mujoco-menagerie`) con un pequeño Python embebido. Comprueba que `pip.mujoco == mujoco.c`: si no coinciden, el propio YAML estaría mal |
| `python3 -m venv --system-site-packages` | El venv puede ver los paquetes del sistema. Cuando además se hace `source` de ROS, eso incluye `rclpy`, que los ejemplos con ROS necesitan. Se usa un único venv para todo |
| `touch .venv/COLCON_IGNORE` | Evita que colcon recorra miles de ficheros de `site-packages` buscando paquetes |
| `pip install mujoco==… mink==… mujoco-menagerie==…` | Instala las versiones exactas. Nunca hace falta `sudo` |
| Escribe `.venv/bin/colcon` | Lanzador de 4 líneas que ejecuta `colcon_core.command.main` (el colcon de apt) con el Python del venv. Con el venv activado, `.venv/bin` va primero en el `PATH` y `colcon build` usa ese Python: los ejecutables Python instalados llevan el venv en su *shebang* y pueden importar `mujoco`, y `colcon test` lanza pytest con el mismo Python |

### `abrir_menagerie.py`
| Función | Descripción |
|---|---|
| `ruta_escena(robot)` | `mm.get(robot)` lee metadatos. `info.xml(info.default_scene)` descarga el robot si hace falta (a `~/.cache/mujoco_menagerie`) y devuelve la ruta del `scene.xml`, que es el robot más el suelo y las luces |
| `en_venv()` | `sys.prefix != sys.base_prefix`: así sabe Python si está en un venv |
| `comprobar_entorno()` | Muestra qué intérprete y qué `mujoco` se están usando, y de qué ruta |
| `simular_headless(modelo, pasos)` | Crea `MjData`, aplica el keyframe `home` si existe (`mj_resetDataKeyframe`) y llama a `mj_step` `pasos` veces. Devuelve `datos.time` |
| `main()` | `MjModel.from_xml_path` compila el MJCF. Después abre el visor (`mujoco.viewer.launch`) o simula en headless |

### `comparar_versiones.py`
| Función | Descripción |
|---|---|
| `ruta_cabecera_vendor(distro)` | `/opt/ros/<distro>/opt/mujoco_vendor/include/mujoco/mujoco.h`: es una ruta fija de apt, sin `source` |
| `formatear_version(3012000)` | `"3.12.0"`. MuJoCo codifica la versión como `MAYOR·10⁶ + MENOR·10³ + PARCHE` |
| `version_c_desde_cabecera(texto)` | Expresión regular `^\s*#define\s+mjVERSION_HEADER\s+(\d+)`. Lanza `ValueError` si no la encuentra |
| `version_python()` | `mujoco.__version__` del intérprete actual |
| `comparar(py, c, congelada)` | Compara dos a dos. Cada error nombra las dos versiones, p. ej. `pip mujoco 3.11.0 != mujoco_vendor 3.12.0` |
| `main()` | Opción `--cabecera` para probar con otro `mujoco.h`. Imprime `OK` (código 0) o `ERROR: …` (código 1) |

### `versiones.py`, `pytest.ini`, `COLCON_IGNORE`
Son los mismos que en el [ejemplo 0.1](../ex_0_1_requisitos/README.md#versionespy):
- `versiones.py` localiza `versions.yaml` con `Path(__file__).parents[2]`.
- `pytest.ini` añade la carpeta al `pythonpath` de los tests.
- `COLCON_IGNORE` saca la carpeta de colcon.

## Cómo funciona por dentro: dos libmujoco
```mermaid
flowchart TB
    V["versions.yaml<br>versión congelada 3.12.0"]
    subgraph PY["Python (venv)"]
        I["import mujoco"] --> L1[".venv/.../mujoco/libmujoco.so.3.12.0"]
    end
    subgraph CPP["C++ / ROS"]
        F["find_package(mujoco_vendor)<br>→ mujoco::mujoco"] --> L2["/opt/ros/rolling/opt/mujoco_vendor/<br>lib/libmujoco.so.3.12.0"]
    end
    V -.->|"comparar_versiones.py"| L1
    V -.->|"comparar_versiones.py"| L2
```
Cada copia es independiente. Si `pip install mujoco` instalara otra versión, un MJCF con atributos nuevos cargaría en Python y fallaría en C++, o al revés. Los resultados numéricos también podrían diferir. Por eso la versión se congela en `versions.yaml` y este script la vigila.

## Tests
```bash
source ~/mujoco_tutorial/.venv/bin/activate
python -m pytest
```
| Test | Qué verifica |
|---|---|
| `test_unit_menagerie.py` | Se ejecuta en un venv; `simular_headless` avanza `pasos × timestep`; `mujoco.__version__` es la congelada |
| `test_unit_versiones.py` | `3012000 → "3.12.0"`, `ValueError` sin `#define`, `comparar` nombra ambas versiones |
| `test_comparar_versiones.py` | Ejecuta el script: con el `mujoco.h` real sale `OK` y código 0; con uno falso de 3.0.0 sale `ERROR: …3.0.0` y código 1 |

Funcionan incluso sin ninguna variable de ROS:
```bash
env -i HOME=$HOME PATH=$HOME/mujoco_tutorial/.venv/bin:/usr/bin:/bin python -m pytest
```

## Problemas frecuentes
| Síntoma | Causa y solución |
|---|---|
| `ModuleNotFoundError: No module named 'mujoco'` | No has activado el venv: `source ~/mujoco_tutorial/.venv/bin/activate` |
| `ERROR: pip mujoco X != mujoco_vendor Y` | Reinstala `pip install mujoco==Y` en el venv, o vuelve a ejecutar `crear_venv.sh` |
| El visor no abre (`GLFW error`) | No hay pantalla; usa `--headless N` |
| `UnboundLocalError: … 'mujoco'` en tu propio script | Un `import mujoco.viewer` dentro de una función. Usa `import mujoco.viewer as visor` (ver [FAQ](../../docs/FAQ.md)) |

## Usar este ejemplo como plantilla (Python sin ROS)
1. Copia la carpeta con `COLCON_IGNORE`, `pytest.ini`, `versiones.py` y `test/`.
2. Pon los scripts en la raíz de la carpeta, ejecutables con `python <script>.py`, y separa la lógica en funciones que no impriman, para poder probarlas.
3. Tests: `test/test_unit_*.py` para las funciones y `test/test_<script>.py`, que ejecuta el script con `subprocess` y comprueba la salida y el código de retorno.
4. Nada de `rclpy`, `ament_index_python` ni rutas de `install/`: debe funcionar con `env -i` y el venv.

## Para saber más
- [MuJoCo Python bindings](https://mujoco.readthedocs.io/en/stable/python.html) y [`MjModel`/`MjData`](https://mujoco.readthedocs.io/en/stable/APIreference/APItypes.html).
- [google-deepmind/mujoco_menagerie](https://github.com/google-deepmind/mujoco_menagerie).
- [`venv`](https://docs.python.org/3/library/venv.html).
