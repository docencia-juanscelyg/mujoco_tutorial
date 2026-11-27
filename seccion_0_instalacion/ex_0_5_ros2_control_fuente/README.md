[← Volver a la Sección 0 – Instalación](../README.md)

# Ejemplo 0.5 – mujoco_ros2_control desde fuente (Release)

> **Tipo de ejemplo:** paquete colcon `ament_python` que usa ROS 2. Sus dos ejecutables orquestan `git` y `colcon`.

En la sección 4 modificaremos y extenderemos `mujoco_ros2_control`. Para eso necesitamos su código fuente **en el workspace**, compilado con la misma versión que el paquete apt. Este ejemplo automatiza el proceso: clona el tag congelado, compila en Release y ejecuta los tests del proyecto.

## Qué aprenderás
- A fijar una dependencia de terceros a un **tag** concreto (`versions.yaml` → `fuentes.mujoco_ros2_control`).
- Qué es un **overlay**: lo compilado en `<ws>/install` tapa al paquete de `/opt/ros/rolling`.
- A compilar en **Release** con colcon y por qué importa.
- A ejecutar y leer los resultados de `colcon test` / `colcon test-result`.

## Requisitos previos
- Ejemplos [0.2](../ex_0_2_paquetes_apt/), [0.3](../ex_0_3_entorno_python/) y [0.4](../ex_0_4_hola_mujoco/).
- `git` y conexión a internet.

## Compilarlo
```bash
cd ~/mujoco_tutorial
source /opt/ros/rolling/setup.bash && source .venv/bin/activate
colcon build --base-paths src/mujoco_tutorial --packages-up-to ex_0_5_ros2_control_fuente
source install/setup.bash
```

## Ejecutarlo
```bash
ros2 run ex_0_5_ros2_control_fuente compilar_fuente --mostrar   # 1. ver las órdenes
ros2 run ex_0_5_ros2_control_fuente compilar_fuente             # 2. clonar + compilar (~1 min)
source install/setup.bash                                       # 3. recargar el overlay
ros2 pkg prefix mujoco_ros2_control                             # 4. → ~/mujoco_tutorial/install/mujoco_ros2_control
ros2 run ex_0_5_ros2_control_fuente tests_fuente                # 5. tests (2-3 min)
```

## Salida esperada
Las órdenes que ejecutaría `compilar_fuente` y el resumen de los tests ya ejecutados:

![compilar_fuente](img/compilar_fuente.png)

```
$ ros2 run ex_0_5_ros2_control_fuente compilar_fuente --mostrar
workspace : /home/<usuario>/mujoco_tutorial
repo      : https://github.com/ros-controls/mujoco_ros2_control.git @ 0.1.4
destino   : /home/<usuario>/mujoco_tutorial/src/Thirdparty/mujoco_ros2_control
$ (cd … && git clone --depth 1 --branch 0.1.4 https://github.com/… …/src/Thirdparty/mujoco_ros2_control)
$ (cd … && …/python -m colcon build --base-paths …/src/Thirdparty --packages-up-to mujoco_ros2_control_tests --cmake-args -DCMAKE_BUILD_TYPE=Release)

$ ros2 run ex_0_5_ros2_control_fuente tests_fuente
OK tests=370 fallos=0
```
Unos 13 tests salen como *skipped*. Es normal (ver [FAQ](../../docs/FAQ.md)).

## Estructura del ejemplo
```
ex_0_5_ros2_control_fuente/
├── img/compilar_fuente.png    # imagen de «Salida esperada»
├── package.xml  setup.py  setup.cfg  resource/
├── launch/
│   ├── mostrar_ordenes.launch.py      # compilar_fuente --mostrar
│   └── resumen_tests.launch.py        # tests_fuente --sin-ejecutar
├── ex_0_5_ros2_control_fuente/
│   ├── espacio_trabajo.py             # rutas: workspace, src/Thirdparty, nombre del repo
│   ├── compilar_fuente.py             # clonar el tag y compilar en Release
│   └── tests_fuente.py                # colcon test + resumen
└── test/
    ├── test_unit_compilar.py          # órdenes generadas (sin clonar)
    ├── test_unit_tests_fuente.py      # parsear_resumen, ficheros_con_fallos, argumentos_test
    └── test_workspace_launch.py       # estado real del workspace (overlay, Release, tests)
```

## Recorrido por los componentes

### `espacio_trabajo.py`
| Función | Descripción |
|---|---|
| `SUBDIR_THIRDPARTY` | `src/Thirdparty`: código de terceros **fuera** del repositorio del tutorial, pero dentro de `src/` para que colcon lo vea |
| `ruta_ws()` | Usa la variable `TUTORIAL_WS` si existe. Si no, deduce el workspace con `get_package_prefix("ex_0_5_ros2_control_fuente")`, que devuelve `<ws>/install/<paquete>`, y sube dos niveles |
| `ruta_thirdparty(ws)` | `<ws>/src/Thirdparty` |
| `nombre_repo(url)` | `…/mujoco_ros2_control.git` → `mujoco_ros2_control`, la carpeta que crea `git clone` |

### `compilar_fuente.py`
| Elemento | Descripción |
|---|---|
| `PAQUETE_FINAL = "mujoco_ros2_control_tests"` | El paquete «hoja» del repositorio. Con `--packages-up-to` se compila él y todas sus dependencias del repo (msgs, plugins, núcleo, demos, lidar 3D) |
| `ordenes(ws, repo, ref, python)` | **Devuelve** las órdenes sin ejecutarlas: `git clone --depth 1 --branch <tag>` (solo si no existe el clon) y `python -m colcon build --base-paths src/Thirdparty --packages-up-to … --cmake-args -DCMAKE_BUILD_TYPE=Release` |
| `tag_actual(destino)` | `git describe --tags --exact-match`. Si el clon no está en el tag de `versions.yaml`, el programa se detiene y explica cómo cambiarlo |
| `main()` | Lee `fuentes.mujoco_ros2_control` con `tutorial_versions.cargar()` y ejecuta (o muestra, con `--mostrar`) cada orden con `cwd=<ws>` |

**¿Por qué `python -m colcon` dentro del script?** Equivale al `colcon` del venv (el lanzador que crea `crear_venv.sh` en el 0.3), pero no depende del `PATH`: usa el mismo Python que ejecuta el script. Así los ejecutables Python que se instalan llevan el venv en su *shebang* y pueden importar `mujoco`.

### `tests_fuente.py`
| Función | Descripción |
|---|---|
| `colcon(ws, *args)` | Ejecuta `python -m colcon …` en la raíz del workspace y captura la salida |
| `paquetes_fuente(ws)` | `colcon list --names-only --base-paths src/Thirdparty` |
| `argumentos_test(base, paquetes, solo_headless)` | `test --base-paths … --packages-select …`. Con `solo_headless` añade al final `--ctest-args -E ^(test_camera_plugin)$`: ese test de terceros necesita render OpenGL con GPU |
| `ejecutar_tests(ws, paquetes)` | `colcon test` con esos argumentos. `solo_headless` sale de `TUTORIAL_SOLO_HEADLESS=1`, la misma variable que omite los tests `solo_local` del tutorial |
| `parsear_resumen(linea)` | Expresión regular sobre `Summary: N tests, E errors, F failures, S skipped`. Admite singular gracias a `s?` |
| `ficheros_con_fallos(texto)` | Líneas de `colcon test-result` de los ficheros de resultados con errores o fallos (descarta el `Summary`) |
| `main()` | Suma los resúmenes de `colcon test-result --test-result-base build/<paquete>` de cada paquete. Imprime `OK tests=N fallos=0` (código 0) o `FALLO …` (código 1). `N = 0` cuenta como fallo. Si hay fallos, lista los ficheros afectados y muestra el detalle de esos paquetes con `colcon test-result --verbose` |

### `launch/`
Dos launch de una sola línea que ejecutan los nodos con argumentos fijos: `--mostrar` y `--sin-ejecutar`. Son útiles como recordatorio de las opciones.

### `package.xml`
`exec_depend` de `tutorial_versions`, de donde se leen repo y tag, y de `python3-yaml`. **No** depende de `mujoco_ros2_control`: ese paquete se compila en tiempo de ejecución.

## Cómo funciona por dentro: el overlay
```mermaid
flowchart TB
    S["source install/setup.bash"] --> B["¿Dónde está mujoco_ros2_control?"]
    B --> W{"1. ~/mujoco_tutorial/install/"}
    W -->|"está: gana"| WS["Versión compilada en el workspace (Release)"]
    W -->|"no está"| A["2. /opt/ros/rolling/<br>versión de apt"]
    A -.- T["Si existe en los dos sitios,<br>la de apt queda tapada"]
```
`install/setup.bash` antepone las rutas del workspace a `AMENT_PREFIX_PATH`, `LD_LIBRARY_PATH`, etc. Cualquier paquete que exista en ambos sitios se toma del workspace. `ros2 pkg prefix <paquete>` dice cuál se está usando.

**Release:** sin `-DCMAKE_BUILD_TYPE=Release`, CMake compila sin optimizar y la simulación puede ir varias veces más lenta.

> **Nota:** mientras exista el overlay, *todas* las demos del tutorial usan tu `mujoco_ros2_control` compilado, no el de apt. Para volver al de apt, borra `build/` e `install/` de esos paquetes (o `src/Thirdparty`) y recompila.

## Tests
```bash
colcon test --base-paths src/mujoco_tutorial --packages-select ex_0_5_ros2_control_fuente
colcon test-result --test-result-base build/ex_0_5_ros2_control_fuente --verbose
```
| Test | Qué verifica |
|---|---|
| `test_unit_compilar.py` | `nombre_repo`. `ordenes` clona solo si no existe la carpeta y siempre compila en Release |
| `test_unit_tests_fuente.py` | `parsear_resumen` con plural, singular y texto sin resumen (`ValueError`). `ficheros_con_fallos`: de 3 ficheros y un `Summary`, devuelve los 2 con errores o fallos. `argumentos_test`: sin GPU termina en `--ctest-args -E ^(test_camera_plugin)$` |
| `test_workspace_launch.py` | **Estado real del workspace**: `ros2 pkg prefix mujoco_ros2_control` dentro de `<ws>/install`, `CMAKE_BUILD_TYPE=Release` en `build/mujoco_ros2_control/CMakeCache.txt`, resultados de tests con 0 fallos y `tests_fuente --sin-ejecutar` → `OK tests=N fallos=0`. Falla hasta que hayas ejecutado los pasos 2 y 5. Las dos últimas comprobaciones dependen de la máquina (los tests de terceros miden tiempos y renderizan): con `TUTORIAL_SOLO_HEADLESS=1` se omiten |

## Problemas frecuentes
| Síntoma | Causa y solución |
|---|---|
| `ERROR: … está en 'None', se esperaba '0.1.4'` | El clon no está en el tag: `git -C src/Thirdparty/mujoco_ros2_control fetch --tags && git … checkout 0.1.4` |
| `ros2 pkg prefix` sigue dando `/opt/ros/rolling` | Falta `source install/setup.bash` después de compilar |
| Los tests tardan mucho | Es normal: 2-3 min y unos 370 tests. Ver [FAQ](../../docs/FAQ.md) |

## Para saber más
- [ros-controls/mujoco_ros2_control](https://github.com/ros-controls/mujoco_ros2_control).
- [colcon: overlays y underlays](https://colcon.readthedocs.io/en/released/user/using-multiple-workspaces.html).
- `colcon test --help`, `colcon test-result --help`.
