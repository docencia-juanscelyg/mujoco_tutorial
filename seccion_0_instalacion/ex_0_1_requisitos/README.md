[← Volver a la Sección 0 – Instalación](../README.md)

# Ejemplo 0.1 – Requisitos del sistema

> **Tipo de ejemplo:** Python **sin ROS**. No es un paquete colcon y no necesita `source` de ROS. Funciona incluso con el `python3` del sistema, antes de crear el entorno virtual.

Antes de instalar nada de MuJoCo hay que saber si la máquina sirve. Este ejemplo es un script de diagnóstico que comprueba la distribución, ROS 2, OpenGL, la GPU y EGL, y lo compara con las versiones congeladas en [`versions.yaml`](../../versions.yaml).

## Qué aprenderás
- Dónde guarda Linux la versión de la distribución (`/etc/os-release`) y cómo leerla.
- Cómo saber si ROS 2 está instalado **sin** hacer `source`: mirando `/opt/ros/<distro>`.
- La diferencia entre los dos modos de render de MuJoCo:
  - **con pantalla** (GLFW + libGL): lo usa el visor interactivo;
  - **offscreen** (EGL): lo usan los tests headless y `MUJOCO_GL=egl`.
- Cómo llamar a una librería C desde Python con `ctypes`, sin compilar nada.

## Requisitos previos
- Ubuntu 26.04 con el `python3` del sistema. Es el primer ejemplo: no necesita ROS, el venv ni nada de MuJoCo instalado, porque precisamente comprueba si la máquina está lista para ellos.

## Ejecutarlo
```bash
cd ~/mujoco_tutorial/src/mujoco_tutorial/seccion_0_instalacion/ex_0_1_requisitos
python3 comprobar_requisitos.py
```

## Salida esperada
Salida real en un equipo con GPU NVIDIA (las líneas en verde son las comprobaciones superadas):

![comprobar_requisitos](img/comprobar_requisitos.png)

```
[OK       ] ubuntu     Ubuntu 26.04.1 LTS (resolute)
[OK       ] ros        ROS 2 rolling instalado en /opt/ros/rolling
[OK       ] opengl     libGL.so.1 cargada, pantalla 'wayland-0'
[OK       ] gpu        NVIDIA GeForce RTX 4070 Laptop GPU, driver 580.178.04
[OK       ] egl        EGL 1.5 (NVIDIA, dispositivo 0)
RESULTADO: VERDE
```
El script termina con código `0` si todo está en verde. Los `AVISO` cuentan como verde. Termina con `1` si hay algún `FALLO`. En una GPU Intel/AMD, la línea `gpu` muestra `render node /dev/dri/renderD128 (Mesa)`.

## Estructura del ejemplo
```
ex_0_1_requisitos/
├── img/comprobar_requisitos.png    # imagen de «Salida esperada»
├── comprobar_requisitos.py      # el ejemplo: las 5 comprobaciones y el main
├── resultado.py                 # tipo Resultado + impresión en tabla con colores
├── versiones.py                 # lee ../../versions.yaml sin ROS
├── pytest.ini                   # configuración de pytest para esta carpeta
├── COLCON_IGNORE                # colcon no trata esta carpeta como paquete
└── test/
    ├── conftest.py                  # marcador solo_local (TUTORIAL_SOLO_HEADLESS=1 lo omite)
    ├── test_unit_requisitos.py      # cada comprobación con ficheros falsos
    └── test_comprobar_requisitos.py # ejecuta el script en tu máquina real
```

## Recorrido por los componentes

### `comprobar_requisitos.py`
El fichero está dividido en cinco secciones, una por comprobación, más el programa principal. Todas las funciones `comprobar_*` devuelven un `Resultado` y no imprimen nada. Así se pueden probar con pytest.

| Función | Qué hace | Cómo lo hace |
|---|---|---|
| `leer_os_release(ruta)` | Convierte `/etc/os-release` en un `dict` | Parte cada línea `CLAVE=valor` por el primer `=` y quita comillas |
| `comprobar_ubuntu(esperada, ruta)` | Comprueba que es Ubuntu 26.04 (resolute) | Compara `ID`, `VERSION_ID` y `VERSION_CODENAME` con la sección `plataforma` de `versions.yaml`. Si `/proc/version` contiene `microsoft`, avisa de WSL2 |
| `comprobar_ros(esperada, raiz)` | Comprueba que ROS 2 Rolling está instalado | Busca `/opt/ros/rolling/setup.bash` y `/opt/ros/rolling/bin/ros2`. Si hay otra distro, la nombra en el mensaje |
| `comprobar_opengl(entorno)` | Comprueba si puede funcionar el visor interactivo | `ctypes.CDLL("libGL.so.1")` y las variables `WAYLAND_DISPLAY` o `DISPLAY` |
| `comprobar_gpu()` | Detecta una GPU con driver | NVIDIA: `nvidia-smi --query-gpu=name,driver_version --format=csv,noheader`. Intel/AMD: existencia de `/dev/dri/renderD*` |
| `cumple_version_egl(version, minima)` | Compara versiones `(mayor, menor)` | Comparación de tuplas de Python: `(1, 5) >= (1, 4)` |
| `_extension(egl, nombre, restype, *argtypes)` | Obtiene una función de **extensión** EGL | `eglGetProcAddress(nombre)` devuelve su dirección y `ctypes.CFUNCTYPE` le da tipo para poder llamarla |
| `comprobar_egl()` | Inicializa EGL sobre la GPU, sin ventana, y lee su versión | Igual que MuJoCo con `MUJOCO_GL=egl`: (1) `eglQueryDevicesEXT` lista las GPU; (2) `eglGetPlatformDisplayEXT(EGL_PLATFORM_DEVICE_EXT, gpu)` abre un *display* sobre una; (3) `eglInitialize` da la versión; (4) `eglQueryString(EGL_VENDOR)` da el fabricante. |
| `todas_las_comprobaciones(plataforma)` | Ejecuta las cinco en orden | |
| `main(argv)` | Punto de entrada | Carga `versions.yaml`, imprime la tabla y devuelve el código de salida |

**Detalles importantes en `comprobar_egl`:**
- `ctypes` no conoce las firmas de las funciones C. Por eso se declaran `restype` y `argtypes`. Si no, `ctypes` supone que todo devuelve `int` de 32 bits, y el puntero `EGLDisplay`, de 64 bits, llegaría truncado.
- **No** se usa `eglGetDisplay(EGL_DEFAULT_DISPLAY)`. Esa llamada intenta conectarse al servidor gráfico de `DISPLAY` y falla si no hay permisos (`XAUTHORITY`), aunque el render sin ventana funcione perfectamente. La *platform device* (`EGL_PLATFORM_DEVICE_EXT`) va directa a la GPU: es lo que usa MuJoCo y lo que de verdad importa en headless.

### `resultado.py`
| Elemento | Descripción |
|---|---|
| `OK`, `AVISO`, `FALLO` | Los tres estados posibles. `AVISO` significa que funciona pero con algo mejorable |
| `Resultado(nombre, estado, detalle)` | `dataclass` que devuelve cada comprobación |
| `imprimir(resultados, color)` | Una línea por resultado, coloreada con códigos ANSI solo si la salida es un terminal |
| `todo_en_verde(resultados)` | `True` si no hay ningún `FALLO` |

### `versiones.py`
Lee `versions.yaml` con `yaml.safe_load`. Como el ejemplo no usa ROS, no puede preguntar al índice de paquetes de ROS (`ament_index`) dónde está el fichero. Lo localiza por su posición: `Path(__file__).parents[2]` es la raíz del repositorio. La sección que usa este ejemplo es:
```yaml
plataforma:
  ubuntu: "26.04"
  ubuntu_codename: resolute
  ros_distro: rolling
```

### `pytest.ini` y `COLCON_IGNORE`
- `pytest.ini`: `pythonpath = .` permite que los tests importen `comprobar_requisitos` y `testpaths = test` indica dónde buscarlos.
- `COLCON_IGNORE`: es un fichero vacío. Le dice a colcon que no recorra esta carpeta al compilar el workspace.

## Cómo funciona por dentro: dos maneras de pintar con OpenGL
MuJoCo renderiza con OpenGL, pero necesita un **contexto** donde dibujar. Hay dos formas de conseguirlo:

```mermaid
flowchart LR
    MJ["Render de MuJoCo"] --> CTX{"Contexto OpenGL"}
    CTX -->|"con pantalla"| GLFW["GLFW + libGL<br>(GLX o Wayland)"]
    CTX -->|"offscreen"| EGL["EGL<br>(solo el driver de la GPU)"]
    GLFW --> XS["Servidor gráfico<br>DISPLAY o WAYLAND_DISPLAY"]
    GLFW --> VIS["Visores: python -m mujoco.viewer,<br>demos de mujoco_ros2_control"]
    EGL --> HL["Tests headless, cámaras simuladas<br>MUJOCO_GL=egl"]
    XS -.->|"si falta: AVISO"| C1["comprobación opengl"]
    HL -.->|"si falla: FALLO"| C2["comprobación egl"]
```

| | Con pantalla | Offscreen |
|---|---|---|
| Librería | GLFW + libGL (GLX o Wayland) | EGL |
| Necesita | Servidor gráfico (`DISPLAY` o `WAYLAND_DISPLAY`) | Solo el driver de la GPU |
| Uso en el tutorial | `python -m mujoco.viewer`, visores de las demos | Tests headless, cámaras simuladas, `MUJOCO_GL=egl` |
| Comprobación | `opengl` | `egl` |

Por eso `opengl` sin pantalla es solo un `AVISO`, porque se puede trabajar en headless. En cambio, `egl` en rojo es un `FALLO`, porque los tests lo necesitan.

## Tests
```bash
source ~/mujoco_tutorial/.venv/bin/activate      # pytest y pyyaml del venv
python -m pytest
```
| Test | Qué verifica |
|---|---|
| `test_unit_requisitos.py` | Cada comprobación con datos controlados: un `os-release` de 24.04 da `FALLO`, un `/opt/ros/jazzy` se nombra en el error… No depende de la máquina |
| `test_comprobar_requisitos.py` | Ejecuta el script con `subprocess` y exige las 5 comprobaciones. `test_sistema_en_verde` (*solo local*: necesita GPU) exige `RESULTADO: VERDE` y código `0`; **depende de tu máquina**, y si falla, el mensaje dice qué comprobación está en rojo. `test_sistema_sin_gpu` es la versión del CI: ningún `FALLO` salvo `gpu`, y código de salida coherente con el resultado |

## Problemas frecuentes
| Síntoma | Causa y solución |
|---|---|
| `ros  FALLO no existe /opt/ros/rolling/setup.bash (hay: jazzy)` | Tienes otra distro de ROS. El tutorial usa Rolling: [instalación](../../docs/instalacion.md) |
| `gpu  FALLO ni nvidia-smi ni /dev/dri/renderD*` | Faltan drivers: `sudo ubuntu-drivers install` y reiniciar |
| `egl  FALLO el driver no ofrece EGL_EXT_platform_device` / `eglInitialize falló` | Driver sin soporte EGL de dispositivo (p. ej. máquina virtual o render por software). Ver [FAQ](../../docs/FAQ.md) |
| `ModuleNotFoundError: yaml` | Instala `python3-yaml` o usa el Python del venv |

## Para saber más
- `man os-release`.
- [Especificación EGL de Khronos](https://registry.khronos.org/EGL/): `eglInitialize`, `eglQueryString`, extensiones `EGL_EXT_device_enumeration` y `EGL_EXT_platform_device`.
- [Documentación de `ctypes`](https://docs.python.org/3/library/ctypes.html).
- [MuJoCo: rendering](https://mujoco.readthedocs.io/en/stable/programming/visualization.html) y la variable `MUJOCO_GL`.
