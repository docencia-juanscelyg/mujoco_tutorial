[← Volver a la Sección 0 – Instalación](../README.md)

# Ejemplo 0.6 – `tutorial_diag`: diagnóstico de la sección 0

> **Tipo de ejemplo:** paquete colcon `ament_python` que usa ROS 2. El paquete se llama `tutorial_diag` y vive en la carpeta `ex_0_6_tutorial_diag`. Es también la **plantilla** de los paquetes Python con ROS: módulos separados, tests unitarios y `launch_testing`, y marcador `solo_local`.

Con una sola orden se comprueba todo lo instalado en la sección 0 y se genera un informe Markdown. Es la forma rápida de saber si un equipo está listo para el resto del tutorial, o de pedir ayuda adjuntando el informe.

## Qué aprenderás
- A organizar una herramienta Python mediana. Comprobaciones, formato del informe y orquestación van en módulos separados.
- A diseñar comprobaciones que **nunca rompen** el programa: cada fallo se convierte en una fila del informe.
- A medir el rendimiento de MuJoCo: factor de tiempo real (RTF) y fotogramas por segundo con render EGL.
- A ejecutar procesos externos con seguridad: timeouts, entornos limpios y grupos de procesos.
- A marcar tests que necesitan GPU (`solo_local`) para poder omitirlos donde no la hay.

## Requisitos previos
Los ejemplos [0.1](../ex_0_1_requisitos/) a [0.5](../ex_0_5_ros2_control_fuente/) hechos, aunque el diagnóstico funciona igual y te dirá qué falta.

## Compilarlo
```bash
cd ~/mujoco_tutorial
source /opt/ros/rolling/setup.bash && source .venv/bin/activate
colcon build --base-paths src/mujoco_tutorial
source install/setup.bash
```

## Ejecutarlo
```bash
colcon test --base-paths src/mujoco_tutorial   # opcional: tests de los paquetes colcon
ros2 run tutorial_diag check                             # ≈ 1 min
ros2 run tutorial_diag check --rapido                    # sin arrancar la simulación ROS
ros2 run tutorial_diag check --solo rendimiento          # una sola sección
ros2 run tutorial_diag check --ci                        # integración continua (ver abajo)
```
Genera `informe_diag_<equipo>_<fecha>.md` en la carpeta actual. El código de salida es `0` si no hay ningún `FALLO`.

`--ci` es para el CI de GitHub Actions del tutorial: sus runners no tienen GPU y renderizan por software, así que un RTF o un FPS por debajo del mínimo se anota como `AVISO` en vez de `FALLO`. El resto de comprobaciones son igual de estrictas.

## Salida esperada
Diagnóstico completo en un equipo preparado. El único `AVISO` es la segunda copia de MuJoCo (`libmujoco-dev`) instalada en el sistema:

![check](img/check.png)

```
· sistema ...
…
[OK   ] Sistema                          Ubuntu                       Ubuntu 26.04.1 LTS (esperado 26.04)
[OK   ] Sistema                          RMW                          RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
[OK   ] MuJoCo                           Python == C                  Python 3.12.0 / C 3.12.0
[OK   ] ROS + MuJoCo                     demo PID headless            /joint_states recibido en 1.2 s
[OK   ] Rendimiento                      tiempo real                  RTF=336.9 (mínimo 10.0)
[OK   ] Rendimiento                      render EGL                   FPS=1099.9 (mínimo 60.0)

Informe: /home/<usuario>/mujoco_tutorial/informe_diag_<equipo>_<fecha>.md  ({'OK': 29, 'AVISO': 1, 'FALLO': 0})
```
El informe empieza con `**Veredicto**: **LISTO**` si no hay fallos y tiene una tabla por sección.

## Qué comprueba
| Sección (`--solo`) | Comprobaciones |
|---|---|
| Sistema (`sistema`) | Ubuntu, ROS y RMW (`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` e instalado) según `versions.yaml`, GPU, pantalla, `ros2` y `git` en el PATH |
| Paquetes apt (`apt`) | `mujoco_vendor` y `mujoco_ros2_control` con la versión congelada. Avisa si hay `libmujoco-dev` |
| Python (`python`) | venv activo con `--system-site-packages`, `rclpy` importable, versiones pip exactas |
| MuJoCo (`mujoco`) | Versión C, obtenida ejecutando `hola_mujoco` del ejemplo 0.4, igual a la de Python. Render EGL de un fotograma |
| Workspace (`workspace`) | Los 5 paquetes colcon de la sección 0 instalados. `mujoco_ros2_control` desde fuente y en Release (ejemplo 0.5) |
| Tests (`tests`) | Ejecuta `pytest` de 0.1 y 0.3 en un entorno **sin variables de ROS**. Lee los resultados de `colcon test` de cada paquete, sin relanzarlos |
| ROS + MuJoCo (`ros`) | Arranca la demo PID headless y espera un `/joint_states`. Se omite con `--rapido` |
| Rendimiento (`rendimiento`) | RTF ≥ 10 simulando el Panda y FPS ≥ 60 renderizando 480×640 con EGL |

## Estructura del ejemplo
```
ex_0_6_tutorial_diag/
├── img/check.png    # imagen de «Salida esperada»
├── package.xml  setup.py  setup.cfg  resource/tutorial_diag
├── launch/
│   ├── diagnostico.launch.py        # check completo
│   └── rendimiento.launch.py        # check --solo rendimiento
├── tutorial_diag/
│   ├── resultado.py                 # Resultado(seccion, nombre, estado, detalle)
│   ├── comprobaciones.py            # una función por sección
│   ├── rendimiento.py               # RTF y FPS
│   ├── informe.py                   # Resultado[] → Markdown
│   └── check.py                     # punto de entrada: argumentos y orquestación
└── test/
    ├── conftest.py                  # marcador solo_local
    ├── test_unit_comprobaciones.py  # funciones puras e informe
    ├── test_unit_rendimiento.py     # RTF, umbrales (y medida real, solo_local)
    ├── test_check_launch.py         # check --rapido genera todas las secciones
    └── test_rendimiento_launch.py   # check --solo rendimiento: RTF ≥ 10, FPS ≥ 60 (solo_local)
```

## Recorrido por los componentes

### `tutorial_diag/resultado.py`
`Resultado(seccion, nombre, estado, detalle)` es una fila del informe. Los estados posibles son `OK`, `AVISO` (funciona, pero hay algo mejorable) y `FALLO`. `ICONO` asigna ✅, ⚠️ y ❌.

### `tutorial_diag/comprobaciones.py`
| Función | Descripción |
|---|---|
| `_ejecutar(cmd, timeout, **kw)` | `subprocess.run` que **nunca lanza**: si el programa no existe o se cuelga, devuelve código 127 |
| `version_apt_coincide(deb, esperada)` | `"0.1.2-2resolute.2026…"` coincide con `"0.1.2"`: compara solo la parte anterior al primer `-`, que es la versión original del proyecto (*upstream*) |
| `resumen_test_result(texto)` | `(tests, fallos+errores)` de la línea `Summary:` de `colcon test-result` |
| `resumen_pytest(texto)` | `(tests, fallos+errores)` de la última línea de `pytest -q` |
| `comprobar_rmw(actual, esperado, instalado)` | `OK` solo si `RMW_IMPLEMENTATION` es el de `plataforma.rmw` y su librería existe en `/opt/ros/<distro>/lib`. Sin la variable es `FALLO`: ROS usaría Fast DDS ([FAQ #42](../../docs/FAQ.md)) |
| `sistema(v)` | `/etc/os-release`, `ROS_DISTRO`, `nvidia-smi` o `/dev/dri/renderD*`, `DISPLAY`/`WAYLAND_DISPLAY` |
| `herramientas()` | `shutil.which("ros2")`, `shutil.which("git")` |
| `paquetes_apt(v)` | `dpkg-query -W -f=${Version} <deb>` comparado con la sección `ros_apt` de `versions.yaml` |
| `entorno_python(v)` | `sys.prefix != sys.base_prefix`, `pyvenv.cfg`, `import rclpy`, `importlib.metadata.version(...)` |
| `mujoco_versiones(v)` | Ejecuta `ros2 run ex_0_4_hola_mujoco hola_mujoco` y lee `MuJoCo librería : X`. Es la versión que carga **de verdad** el lado C++ |
| `render_offscreen()` | Renderiza un fotograma 64×64 con `mujoco.Renderer` en un **proceso aparte** con `MUJOCO_GL=egl`. Si el driver se cuelga, no arrastra al diagnóstico |
| `workspace(ws)` | `get_package_prefix` de cada paquete. Comprueba que `mujoco_ros2_control` está bajo `<ws>/install` y que `CMakeCache.txt` dice `Release` |
| `entorno_sin_ros()` | Entorno mínimo: `HOME`, `PATH` del venv, variables de pantalla, `TUTORIAL_SOLO_HEADLESS` y las de EGL por software, **sin** nada de ROS |
| `tests_python(raiz)` | `python -m pytest -q` en cada carpeta de `EJEMPLOS_PYTHON` con `entorno_sin_ros()`. Demuestra que esos ejemplos no dependen de ROS |
| `tests_colcon(ws)` | `colcon test-result --test-result-base build/<paquete>` para cada uno de `PAQUETES_COLCON` |
| `simulacion_headless(dominio=99)` | Lanza `03_pid_control.launch.py headless:=true` en su propio grupo de procesos (`start_new_session=True`). Espera con `ros2 topic echo --once /joint_states sensor_msgs/msg/JointState` y al final para todo el grupo con `os.killpg` |

> **¿Por qué `ros2 topic echo` con el tipo explícito?** Sin el tipo, `echo` se lo pregunta al daemon de ROS 2. Si el topic aún no existe, termina al instante con *Could not determine the type* en vez de esperar ([FAQ](../../docs/FAQ.md)).

### `tutorial_diag/rendimiento.py`
| Función | Descripción |
|---|---|
| `factor_tiempo_real(t_sim, t_pared)` | `t_sim / t_pared`. Devuelve `inf` si `t_pared = 0` |
| `_cargar_robot()` | Escena por defecto del Panda de Menagerie, en su keyframe 0 |
| `medir_rtf(5.0)` | `mj_step` durante 5 s simulados, cronometrados con `time.perf_counter()` |
| `medir_fps(2.0)` | `with mujoco.Renderer(m, 480, 640) as r:` y bucle `update_scene` + `render` durante 2 s de reloj |
| `estado_umbral(valor, minimo, estricto)` | `OK` si `valor ≥ minimo`; si no, `FALLO`, o `AVISO` con `estricto=False` (modo `--ci`) |
| `comprobar_rendimiento(estricto)` | Filas `tiempo real` (OK si RTF ≥ 10) y `render EGL` (OK si FPS ≥ 60) |

### `tutorial_diag/informe.py`
- `resumen(resultados)`: cuenta los resultados por estado.
- `generar_markdown(resultados, meta)`: escribe la cabecera con el veredicto `LISTO` o `NO LISTO` y una tabla por sección, en orden de aparición. Escapa los `|` del detalle para no romper la tabla.

### `tutorial_diag/check.py`
| Elemento | Descripción |
|---|---|
| `os.environ.setdefault("MUJOCO_GL", "egl")` | En la **primera línea**: MuJoCo elige el backend de OpenGL al importarse por primera vez |
| `SECCIONES` | Nombres cortos, en orden de ejecución. Son los valores válidos de `--solo` |
| `ruta_ws()` | `TUTORIAL_WS` o `get_package_prefix("tutorial_diag")/../..` |
| `raiz_tutorial(ws)` | `TUTORIAL_REPO` o `<ws>/src/mujoco_tutorial`, donde están los ejemplos sin colcon |
| `ejecutar(secciones, ws)` | Tabla `nombre → lambda`. Cada sección va en un `try`: si lanza una excepción, se anota como `error interno` y se sigue |
| `main()` | Opciones `--rapido`, `--solo` (repetible), `--ci` y `--salida`. Imprime la tabla, escribe el informe y devuelve 0 o 1 |

### `test/conftest.py`
Registra el marcador `solo_local`. Si `TUTORIAL_SOLO_HEADLESS=1`, `pytest_collection_modifyitems` añade `skip` a los tests marcados, por ejemplo en una máquina de integración continua sin GPU.

### `package.xml` y `setup.py`
- `exec_depend` de `ex_0_4_hola_mujoco` y `mujoco_ros2_control_demos`, porque el diagnóstico los **ejecuta**, y de `python3-pytest`, porque lanza pytest en los ejemplos sin ROS.
- `entry_points` crea el ejecutable `check`.

## Cómo funciona por dentro
```mermaid
flowchart LR
    CLI["ros2 run tutorial_diag check<br>--rapido, --solo, --salida"] --> SEL["secciones a ejecutar<br>(SECCIONES en orden)"]
    SEL --> BUC["ejecutar(): tabla nombre → función"]
    BUC --> TRY{"¿la sección<br>lanza una excepción?"}
    TRY -->|"no"| RES["lista de Resultado<br>OK / AVISO / FALLO"]
    TRY -->|"sí"| ERR["Resultado: error interno (FALLO)"]
    ERR --> RES
    RES --> TERM["tabla en la terminal"]
    RES --> MD["generar_markdown()<br>informe_diag_equipo_fecha.md"]
    RES --> VER{"¿algún FALLO?"}
    VER -->|"no"| LISTO["LISTO, código 0"]
    VER -->|"sí"| NOLISTO["NO LISTO, código 1"]
```
Cada sección es independiente: una excepción en una se anota como `error interno` y el diagnóstico sigue con las demás. Las comprobaciones que pueden colgarse (render EGL, demo ROS) se ejecutan en **procesos aparte** con tiempo límite, así que el informe siempre se genera. Solo los `FALLO` cambian el veredicto: los `AVISO` señalan algo mejorable que no impide seguir el tutorial.

## Tests
```bash
colcon test --base-paths src/mujoco_tutorial --packages-select tutorial_diag
colcon test-result --test-result-base build/tutorial_diag --verbose
TUTORIAL_SOLO_HEADLESS=1 colcon test --packages-select tutorial_diag   # sin GPU
```
| Test | Qué verifica |
|---|---|
| `test_unit_comprobaciones.py` | `version_apt_coincide`, `resumen_test_result`, `resumen_pytest`; el informe tiene sus secciones, el veredicto correcto y los `|` escapados |
| `test_unit_rendimiento.py` | `factor_tiempo_real` y `estado_umbral` (59 FPS con mínimo 60 → `FALLO`, o `AVISO` en modo CI). *Solo local*: `comprobar_rendimiento` devuelve las dos filas `RTF=` y `FPS=` |
| `test_check_launch.py` | `check --rapido` termina, el informe tiene todas las secciones y ninguna `error interno`. No exige verde: eso depende de la máquina |
| `test_rendimiento_launch.py` | *Solo local*: `check --solo rendimiento` da RTF ≥ 10 y FPS ≥ 60 en `OK` |

## Problemas frecuentes
| Síntoma | Causa y solución |
|---|---|
| `C (mujoco_vendor)  FALLO no se pudo ejecutar hola_mujoco` | Falta compilar el ejemplo 0.4 o hacer `source install/setup.bash` |
| `Paquetes colcon … sin resultados` (AVISO) | No se ha ejecutado `colcon test` de ese paquete |
| `demo PID headless FALLO sin /joint_states` | Revisa el ejemplo 0.2. Otro proceso en el dominio 99 también puede interferir |
| `libmujoco-dev` (AVISO) | Hay una segunda copia de MuJoCo de Ubuntu. Ver [FAQ](../../docs/FAQ.md) |

## Para saber más
- [`subprocess`](https://docs.python.org/3/library/subprocess.html): `timeout`, `start_new_session`.
- [MuJoCo: `mujoco.Renderer`](https://mujoco.readthedocs.io/en/stable/python.html#rendering).
- [launch_testing](https://github.com/ros2/launch/tree/rolling/launch_testing).
