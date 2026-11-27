[← Volver a la Sección 0 – Instalación](../README.md)

# Ejemplo 0.4 – Hola MuJoCo en C++

> **Tipo de ejemplo:** paquete colcon `ament_cmake` (C++). Es también la **plantilla** de los paquetes C++ del tutorial.

Este es el programa C++ más pequeño que usa MuJoCo. Carga un péndulo, lo simula 1 s y comprueba que la librería enlazada es la de `mujoco_vendor`. El valor del ejemplo está sobre todo en el `CMakeLists.txt`: muestra cómo enlazar MuJoCo correctamente en un workspace de ROS 2.

## Qué aprenderás
- A enlazar MuJoCo con `find_package(mujoco_vendor)` + `mujoco::mujoco`, y por qué **nunca** con `find_package(mujoco)`.
- El ciclo básico de la API C: `mj_loadXML` → `mj_makeData` → `mj_step` → liberar.
- A envolver los objetos C de MuJoCo en `std::unique_ptr` (RAII).
- A instalar modelos MJCF en `share/` y encontrarlos con `ament_index_cpp`.
- A escribir gtests con MuJoCo y un launch test que comprueba la salida de un binario.

## Requisitos previos
[Ejemplo 0.2](../ex_0_2_paquetes_apt/), que instala `mujoco_vendor`, y [ejemplo 0.3](../ex_0_3_entorno_python/), que crea el venv.

## Compilarlo
```bash
cd ~/mujoco_tutorial
source /opt/ros/rolling/setup.bash && source .venv/bin/activate
colcon build --base-paths src/mujoco_tutorial --packages-up-to ex_0_4_hola_mujoco
source install/setup.bash
```
`--packages-up-to` compila también `tutorial_versions`, del que depende.

## Ejecutarlo
```bash
ros2 run ex_0_4_hola_mujoco hola_mujoco
ros2 run ex_0_4_hola_mujoco hola_mujoco /ruta/a/otro_modelo.xml   # cualquier MJCF
ros2 launch ex_0_4_hola_mujoco hola_mujoco.launch.py
```

## Salida esperada
El péndulo de `models/pendulo.xml` soltado desde qpos = π/2, como en `hola_mujoco`. El programa no tiene visor: el GIF muestra la misma simulación renderizada sin pantalla. El rótulo da el mismo `qpos[0]` que imprime la terminal:

![hola_mujoco](img/hola_mujoco.gif)

```
MuJoCo cabeceras : 3.12.0
MuJoCo librería  : 3.12.0
versions.yaml    : 3.12.0
Modelo '…/share/ex_0_4_hola_mujoco/models/pendulo.xml': nq=1 nv=1 nu=0, timestep=0.0010 s
  t=0.001 s  qpos[0]=+1.5708 rad
  t=0.201 s  qpos[0]=+1.3746 rad
  …
Hola MuJoCo: 1000 pasos, t_final=1.000 s
```
Comprueba que el binario usa la librería del vendor:
```bash
ldd install/ex_0_4_hola_mujoco/lib/ex_0_4_hola_mujoco/hola_mujoco | grep mujoco
# libmujoco.so.3.12.0 => /opt/ros/rolling/opt/mujoco_vendor/lib/libmujoco.so.3.12.0
```

## Estructura del ejemplo
```
ex_0_4_hola_mujoco/
├── img/hola_mujoco.gif    # imagen de «Salida esperada»
├── CMakeLists.txt                  # cómo compilar, instalar y probar (PLANTILLA)
├── package.xml                     # dependencias: mujoco_vendor, tutorial_versions…
├── include/ex_0_4_hola_mujoco/
│   └── simulacion.hpp              # API de la librería: ModelPtr, cargar_modelo…
├── src/
│   ├── simulacion.cpp              # implementación de la librería
│   └── hola_mujoco.cpp             # el ejecutable
├── models/pendulo.xml              # péndulo de 1 m y 1 kg
├── launch/hola_mujoco.launch.py
└── test/
    ├── test_unit_simulacion.cpp    # gtest: versiones, carga de modelos
    ├── test_unit_mil_pasos.cpp     # gtest: 1000 pasos, tiempo y energía
    └── test_hola_mujoco.launch.py  # launch test: ejecuta el binario y lee su salida
```

## Recorrido por los componentes

### `CMakeLists.txt`
| Bloque | Qué hace |
|---|---|
| Opciones | C++17, `RelWithDebInfo` si colcon no fija otro tipo, avisos `-Wall -Wextra -Wpedantic` |
| `find_package(mujoco_vendor)` | Define el target importado `mujoco::mujoco`, con cabeceras y `libmujoco.so` de `/opt/ros/rolling/opt/mujoco_vendor`. `find_package(mujoco)` podría encontrar el `libmujoco-dev` de Ubuntu, que es otra versión |
| `find_package(tutorial_versions)` | Define `TUTORIAL_MUJOCO_C_VERSION`, leída de `versions.yaml` (ver [tutorial_versions](../../common/tutorial_versions/)) |
| `add_library(${PROJECT_NAME}_lib …)` | El código reutilizable va en una librería que enlazan el ejecutable **y** los tests |
| `POSITION_INDEPENDENT_CODE ON` | Compila con `-fPIC`. Sin esto, un paquete que meta esta librería estática dentro de una compartida falla al enlazar (`recompile with -fPIC`) |
| `target_include_directories(... BUILD_INTERFACE / INSTALL_INTERFACE)` | Ruta de cabeceras al compilar este paquete y al usarlo desde otro |
| `target_link_libraries(... PUBLIC mujoco::mujoco ...)` | `PUBLIC` hace que quien enlace la librería herede MuJoCo |
| `target_compile_definitions(... TUTORIAL_MUJOCO_C_VERSION=...)` | Pasa la versión congelada al C++ como macro de texto |
| `install(TARGETS hola_mujoco RUNTIME DESTINATION lib/${PROJECT_NAME})` | `lib/<paquete>/` es donde lo busca `ros2 run` |
| `install(DIRECTORY models launch DESTINATION share/...)` | Instala los modelos y launch donde los encuentra `ament_index` |
| `ament_add_gtest(...)` | Un ejecutable gtest por fichero de test |
| `add_launch_test(... ENV HOLA_MUJOCO_BIN=$<TARGET_FILE:hola_mujoco>)` | Ejecuta el launch test pasándole la ruta del binario en una variable de entorno |
| `ament_export_targets / ament_export_dependencies` | Permiten que otro paquete use esta librería con `find_package(ex_0_4_hola_mujoco)` |

### `package.xml`
| Etiqueta | Por qué |
|---|---|
| `<depend>mujoco_vendor</depend>` | Hace falta al compilar y al ejecutar: es la única fuente de MuJoCo C |
| `<build_depend>tutorial_versions</build_depend>` | Solo se lee al configurar CMake |
| `<depend>ament_index_cpp</depend>` | Para `get_package_share_path` |
| `<test_depend>ament_cmake_gtest</test_depend>`, `launch_testing_ament_cmake` | Solo para `colcon test` |

### `include/ex_0_4_hola_mujoco/simulacion.hpp` y `src/simulacion.cpp`
| Elemento | Descripción |
|---|---|
| `ModelDeleter`, `DataDeleter` | Llaman a `mj_deleteModel` y `mj_deleteData`. Son los «deleters» de `unique_ptr` |
| `ModelPtr`, `DataPtr` | `std::unique_ptr<mjModel, ModelDeleter>`… `m.get()` da el puntero crudo para la API C |
| `ruta_modelo(nombre)` | `ament_index_cpp::get_package_share_path("ex_0_4_hola_mujoco") / "models" / nombre`. En Rolling se usa `get_package_share_path`, no `get_package_share_directory` |
| `cargar_modelo(ruta)` | `mj_loadXML(ruta, nullptr, error, 1000)`. Si devuelve `nullptr`, lanza `std::runtime_error` con el mensaje de MuJoCo |
| `formatear_version(v)` | `3012000 → "3.12.0"` |
| `version_mujoco_runtime()` | `mj_version()`: la versión de la `libmujoco.so` cargada **en ejecución** |
| `version_mujoco_cabeceras()` | `mjVERSION_HEADER`: la versión de `mujoco.h` **al compilar** |

### `src/hola_mujoco.cpp`
| Paso | Código | Explicación |
|---|---|---|
| 0 | `mjVERSION_HEADER != mj_version()` | Si difieren, el binario se compiló contra un MuJoCo y se ejecuta con otro: sale con error |
| 1 | `cargar_modelo(ruta)` | Usa el argumento de la línea de órdenes o el `pendulo.xml` instalado. Imprime `nq`, `nv`, `nu`; en MuJoCo 3.12 son `mjtSize` (int64), por eso el `%lld` |
| 2 | `DataPtr d(mj_makeData(m.get()))` | Crea el estado. Condición inicial: `qpos[0] = π/2` |
| 3 | `mj_step(m.get(), d.get())` ×1000 | Cada paso avanza `m->opt.timestep` (0.001 s). Imprime `qpos[0]` cada 200 pasos |

### `models/pendulo.xml`
| Elemento MJCF | Significado |
|---|---|
| `<option timestep="0.001" integrator="RK4" gravity="0 0 -9.81"/>` | Paso de 1 ms, Runge-Kutta 4 y gravedad estándar |
| `<body name="pendulo">` | Cuerpo móvil colgado del origen |
| `<joint type="hinge" axis="0 1 0" damping="0"/>` | Bisagra en Y sin rozamiento: 1 grado de libertad (`nq = nv = 1`) |
| `<geom type="capsule" fromto="0 0 0 0 0 -1" mass="0"/>` | Varilla de 1 m sin masa |
| `<geom type="sphere" pos="0 0 -1" mass="1"/>` | Masa de 1 kg en el extremo |
| `<light>`, suelo `plane` | Solo visuales |

### `launch/hola_mujoco.launch.py`
Un `launch_ros.actions.Node` con `output="screen"`. El programa no usa ROS, pero así se puede lanzar junto a otros nodos.

## Cómo funciona por dentro: `mjModel` y `mjData`
```mermaid
flowchart LR
    XML["pendulo.xml"] -->|"mj_loadXML"| M["mjModel (constante)<br>timestep, masas,<br>geometría, joints"]
    M -->|"mj_makeData"| D0["mjData en t<br>time, qpos, qvel, qacc,<br>fuerzas, contactos…"]
    D0 -->|"mj_step(m, d)"| D1["mjData en t + timestep"]
    D1 -.->|"siguiente paso"| D0
```
La separación permite tener varios estados (`mjData`) para un mismo modelo, por ejemplo para simular en paralelo. En Python es igual: `mujoco.MjModel` y `mujoco.MjData` (ver [ejemplo 0.3](../ex_0_3_entorno_python/)).

## Tests
```bash
colcon test --base-paths src/mujoco_tutorial --packages-select ex_0_4_hola_mujoco
colcon test-result --test-result-base build/ex_0_4_hola_mujoco --verbose
```
| Test | Qué verifica |
|---|---|
| `test_unit_simulacion` | `formatear_version`; librería == cabeceras == `versions.yaml`; el péndulo carga con `nq = 1` y `timestep = 0.001`; un fichero inexistente lanza excepción |
| `test_unit_mil_pasos` | Tras 1000 pasos, `|t − 1000·timestep| < 1e-9`. Partiendo de 90°, `|qpos| ≤ π/2 + 0.01` en todos los pasos (sin rozamiento no gana energía) y `qpos`/`qvel` siempre finitos |
| `test_hola_mujoco.launch.py` | Ejecuta el binario: código 0, las tres versiones iguales y `Hola MuJoCo: 1000 pasos, t_final=1.000 s` |

El launch test tiene dos clases:
- un test **activo**, que espera a que el proceso termine (`assertWaitForShutdown`);
- un test `post_shutdown_test`, que analiza la salida completa.

Sin el test activo, `launch_testing` mataría el proceso nada más arrancar.

## Usar este ejemplo como plantilla C++
1. Copia `CMakeLists.txt` y `package.xml` y cambia el nombre del proyecto.
2. Código reutilizable en una librería; ejecutables y tests la enlazan.
3. Modelos en `models/`, instalados en `share/`, localizados con `ament_index_cpp::get_package_share_path`.
4. MuJoCo siempre con `find_package(mujoco_vendor)` + `mujoco::mujoco`.

## Problemas frecuentes
| Síntoma | Causa y solución |
|---|---|
| `get_package_share_directory.hpp: No such file` | En Rolling se usa `get_package_share_path.hpp` |
| Aviso `format '%d' expects 'int'` al imprimir `m->nq` | `mjtSize` es int64: usa `%lld` y `static_cast<long long>` |
| `ERROR: cabeceras y librería de MuJoCo no coinciden` | Hay otro `libmujoco` delante en `LD_LIBRARY_PATH`, o se encontró `libmujoco-dev`. Ver [FAQ](../../docs/FAQ.md) |

## Para saber más
- [MuJoCo: programación en C](https://mujoco.readthedocs.io/en/stable/programming/index.html): `mj_loadXML`, `mj_makeData`, `mj_step`.
- [Referencia de MJCF](https://mujoco.readthedocs.io/en/stable/XMLreference.html).
- [ament_cmake: guía](https://docs.ros.org/en/rolling/How-To-Guides/Ament-CMake-Documentation.html).
