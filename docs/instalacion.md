[← Volver al índice del tutorial](../README.md)

# Guía de instalación

Plataforma única soportada: **Ubuntu 26.04 nativo + ROS 2 Rolling por apt**. Las versiones exactas están en [../versions.yaml](../versions.yaml). Cada paso corresponde a un ejemplo de la sección 0, cuyo README explica en detalle qué se instala y por qué. Al final, `ros2 run tutorial_diag check` lo verifica todo.

> WSL2 no está soportado oficialmente. Docker no se usa en el tutorial.

Tiempo total aproximado: 30–45 min (la mayor parte, descargas).

---

## Paso 1 – Sistema base (ejemplo 0.1)

1. **Ubuntu 26.04** instalado de forma nativa.
2. **Drivers de GPU**:
   - NVIDIA: `sudo ubuntu-drivers install` y reiniciar. Comprobar con `nvidia-smi`.
   - Intel/AMD: los drivers Mesa vienen de serie; debe existir `/dev/dri/renderD128`.
3. **ROS 2 Rolling** por apt (guía oficial de instalación de Rolling para Ubuntu) y **Cyclone DDS** como RMW:
   ```bash
   sudo apt install ros-rolling-rmw-cyclonedds-cpp
   ```
   En `~/.bashrc`:
   ```bash
   source /opt/ros/rolling/setup.bash
   export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
   ```
   El tutorial se ha validado con Cyclone DDS (`plataforma.rmw` en `versions.yaml`). Con el RMW por defecto de Rolling (Fast DDS), la navegación con EasyNav del ejemplo 5.3 no funciona ([FAQ #42](FAQ.md)).
4. Herramientas:
   ```bash
   sudo apt install git python3-venv python3-colcon-common-extensions python3-rosdep
   ```
5. Comprobar la máquina (sirve el `python3` del sistema):
   ```bash
   python3 ~/mujoco_tutorial/src/mujoco_tutorial/seccion_0_instalacion/ex_0_1_requisitos/comprobar_requisitos.py
   ```

> A fecha de congelación (2026-11-26), los paquetes `ros-rolling-mujoco-*` de resolute están en el repositorio **`ros2-testing`** de packages.ros.org. Si `apt-cache policy ros-rolling-mujoco-vendor` no muestra candidato, ver [FAQ](FAQ.md#2-ros-rolling-mujoco--no-se-encuentra-con-apt).

## Paso 2 – Paquetes MuJoCo de ROS (ejemplo 0.2)

```bash
sudo apt install ros-rolling-mujoco-vendor \
                 ros-rolling-mujoco-ros2-control \
                 ros-rolling-mujoco-ros2-control-demos
```
Comprobar la versión de MuJoCo que trae el vendor (debe coincidir con `mujoco.c` de `versions.yaml`):
```bash
grep mjVERSION_HEADER /opt/ros/rolling/opt/mujoco_vendor/include/mujoco/mujoco.h
# #define mjVERSION_HEADER 4002000   ->  4.2.0
```
Prueba rápida, sin ventana:
```bash
ros2 launch mujoco_ros2_control_demos 03_pid_control.launch.py headless:=true
# otra terminal:
ros2 topic hz /joint_states      # ~50 Hz
```

## Paso 3 – Workspace y entorno virtual Python (ejemplo 0.3)

```bash
mkdir -p ~/mujoco_tutorial/src && cd ~/mujoco_tutorial/src
git clone <URL del repositorio del tutorial> mujoco_tutorial
bash mujoco_tutorial/seccion_0_instalacion/ex_0_3_entorno_python/tools/crear_venv.sh ~/mujoco_tutorial
```
El script crea `~/mujoco_tutorial/.venv` con `--system-site-packages`. Dentro deja un `COLCON_IGNORE` para que colcon no lo recorra, e instala las versiones pip de `versions.yaml`: `mujoco`, `mink` y `mujoco-menagerie`.

Qué cargar en cada terminal depende del ejemplo:

| Ejemplo | Qué cargar |
|---|---|
| Python **sin ROS** (0.1, 0.3, y en el futuro la mayoría de las secciones 1 y 2) | solo `source ~/mujoco_tutorial/.venv/bin/activate` |
| C++ o con ROS (paquetes colcon) | `source /opt/ros/rolling/setup.bash`, luego `source ~/mujoco_tutorial/.venv/bin/activate` y, tras compilar, `source ~/mujoco_tutorial/install/setup.bash` |

Prueba rápida sin ROS:
```bash
source ~/mujoco_tutorial/.venv/bin/activate
cd ~/mujoco_tutorial/src/mujoco_tutorial/seccion_0_instalacion/ex_0_3_entorno_python
python abrir_menagerie.py --headless 1000
python comparar_versiones.py      # OK: MuJoCo 3.12.0 en Python, C (mujoco_vendor) y versions.yaml
```

## Paso 4 – Compilar los paquetes colcon del tutorial (0.2, 0.4, 0.5, 0.6)

Los ejemplos Python sin ROS no se compilan: tienen `COLCON_IGNORE`. Para el resto, **siempre con el venv activado**. `crear_venv.sh` deja en `.venv/bin/colcon` un lanzador que ejecuta el colcon de apt con el Python del venv; así los ejecutables Python quedan con el intérprete del venv y pueden importar `mujoco` (ver [FAQ](FAQ.md)). Compruébalo con `which colcon` → `.../.venv/bin/colcon`.
```bash
cd ~/mujoco_tutorial
rosdep install --from-paths src --ignore-src -r -y      # dependencias de sistema (sudo)
colcon build --base-paths src/mujoco_tutorial
source install/setup.bash
ros2 run ex_0_4_hola_mujoco hola_mujoco
```
Comprobar que el binario C++ usa la libmujoco del vendor:
```bash
ldd install/ex_0_4_hola_mujoco/lib/ex_0_4_hola_mujoco/hola_mujoco | grep mujoco
# libmujoco.so.4.2.0 => /opt/ros/rolling/opt/mujoco_vendor/lib/libmujoco.so.4.2.0
```

## Paso 5 – mujoco_ros2_control desde fuente (ejemplo 0.5)

```bash
ros2 run ex_0_5_ros2_control_fuente compilar_fuente     # ~1 min
source install/setup.bash
ros2 pkg prefix mujoco_ros2_control                          # -> ~/mujoco_tutorial/install/...
```
Clona el tag de `versions.yaml` en `src/Thirdparty/` (fuera del repositorio del tutorial) y lo compila en Release. Desde ese momento, **este overlay sustituye al paquete apt** en el workspace.

Para ejecutar y resumir sus tests (unos 2–3 min, 390 tests):
```bash
ros2 run ex_0_5_ros2_control_fuente tests_fuente        # OK tests=390 fallos=0
```

## Paso 6 – Diagnóstico (ejemplo 0.6)

```bash
colcon test --base-paths src/mujoco_tutorial   # tests de los paquetes colcon
ros2 run tutorial_diag check                              # ≈ 1 min; ejecuta también los pytest de 0.1 y 0.3 sin ROS
```
Genera `informe_diag_<equipo>_<fecha>.md` con el veredicto **LISTO** si no hay fallos. Si necesitas ayuda, adjunta ese informe.

## Actualizar una instalación existente

En Rolling, `apt upgrade` puede traer otra versión de MuJoCo (p. ej. `mujoco_vendor` 0.1.3 pasó de MuJoCo 3.12.0 a 4.2.0). Tras actualizar el repositorio del tutorial (`git pull`, que trae el `versions.yaml` nuevo):
```bash
cd ~/mujoco_tutorial
sudo apt update && sudo apt upgrade                     # paquetes ROS al día
bash src/mujoco_tutorial/seccion_0_instalacion/ex_0_3_entorno_python/tools/crear_venv.sh
python3 src/mujoco_tutorial/tools/clonar_terceros.py    # terceros en los commits nuevos
source /opt/ros/rolling/setup.bash && source .venv/bin/activate
rosdep install --from-paths src --ignore-src -r -y --rosdistro rolling
rm -rf build install log                                # lo compilado enlaza con la libmujoco vieja
```
y repetir los pasos 4 a 6. `crear_venv.sh` desinstala antes el MuJoCo de pip anterior si la versión cambia (FAQ #44). Si `ldd` de un ejecutable del workspace dice `libmujoco.so.<versión vieja> => not found`, falta el `rm -rf build install log` y recompilar.

---

## Resumen de rutas

| Ruta | Contenido |
|---|---|
| `~/mujoco_tutorial/src/mujoco_tutorial/` | Repositorio del tutorial |
| `~/mujoco_tutorial/src/Thirdparty/` | Código de terceros compilado desde fuente (0.5) |
| `~/mujoco_tutorial/.venv/` | Entorno virtual Python (con `COLCON_IGNORE`) |
| `~/.cache/mujoco_menagerie/` | Modelos de Menagerie descargados |
| `/opt/ros/rolling/opt/mujoco_vendor/` | Librería C y cabeceras de MuJoCo |

Si algo falla, consulta [FAQ.md](FAQ.md).
