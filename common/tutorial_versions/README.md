[← Volver al índice del tutorial](../../README.md)

# tutorial_versions – versiones congeladas para paquetes colcon

> **Tipo:** paquete colcon `ament_cmake` de apoyo. No es un ejemplo en sí: lo usan los demás paquetes.

[`versions.yaml`](../../versions.yaml) es la única fuente de números de versión del tutorial. Este paquete lo instala y lo expone a Python y a CMake, para que ningún paquete escriba versiones a mano.

## Uso

**Python (con ROS):**
```python
from tutorial_versions import cargar
v = cargar()
v["mujoco"]["c"]          # "3.12.0"
```
Declara `<exec_depend>tutorial_versions</exec_depend>` en el `package.xml`.

**CMake (C++):**
```cmake
find_package(tutorial_versions REQUIRED)
target_compile_definitions(mi_target PRIVATE
  TUTORIAL_MUJOCO_C_VERSION="${TUTORIAL_MUJOCO_C_VERSION}")
```
Declara `<build_depend>tutorial_versions</build_depend>`. Ver el [ejemplo 0.4](../../seccion_0_instalacion/ex_0_4_hola_mujoco/).

Los ejemplos Python **sin ROS** no usan este paquete: tienen su propio `versiones.py`.

Así se ve desde Python y desde C++. `hola_mujoco` (0.4) compara la versión de la librería con la de `versions.yaml`, que recibe de CMake:

![uso](img/uso.png)

## Componentes
| Fichero | Descripción |
|---|---|
| `CMakeLists.txt` | Instala `../../versions.yaml` en `share/tutorial_versions/` y el módulo Python. Registra el fichero de extras con `ament_package(CONFIG_EXTRAS …)` |
| `cmake/tutorial_versions-extras.cmake` | Se ejecuta en cada `find_package(tutorial_versions)`. Lee la línea `c: "X.Y.Z"` del YAML con una expresión regular y define `TUTORIAL_MUJOCO_C_VERSION` y `TUTORIAL_VERSIONS_YAML`. Si no reconoce el formato, falla al configurar |
| `tutorial_versions/__init__.py` | `ruta_versions_yaml()` (vía `ament_index_python`) y `cargar(ruta=None)` → `dict` |
| `test/test_cargar.py` | El YAML fuente tiene las claves mínimas y cumple `pip.mujoco == mujoco.c` |
| `package.xml` | `ament_cmake` + `ament_cmake_python`; ejecuta con `python3-yaml` |
| `img/uso.png` | Imagen de la sección *Uso* |

## Importante
Se instala una **copia** del YAML. Si editas `versions.yaml`, recompila:
```bash
colcon build --packages-select tutorial_versions
```
