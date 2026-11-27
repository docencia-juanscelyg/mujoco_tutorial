[← Volver al índice del tutorial](../README.md)

# Sección 0 – Instalación

Deja la máquina lista y verificada. Sigue en paralelo la guía [docs/instalacion.md](../docs/instalacion.md): cada paso de la guía corresponde a un ejemplo.

| Ej. | Carpeta | Tipo | Qué muestra |
|---|---|---|---|
| 0.1 | [ex_0_1_requisitos](ex_0_1_requisitos/) | Py sin ROS | Diagnóstico de distro, ROS, OpenGL, GPU y EGL; diferencia entre render con pantalla y offscreen |
| 0.2 | [ex_0_2_paquetes_apt](ex_0_2_paquetes_apt/) | Py + ROS | Demos de `mujoco_ros2_control` con y sin ventana; mover el brazo y verificar `/joint_states` (50 Hz) |
| 0.3 | [ex_0_3_entorno_python](ex_0_3_entorno_python/) | Py sin ROS | venv con versiones fijadas; robot de Menagerie; comparar MuJoCo Python vs C |
| 0.4 | [ex_0_4_hola_mujoco](ex_0_4_hola_mujoco/) | C++ (colcon) | «Hola MuJoCo» con `mujoco::mujoco`; gtest de 1000 pasos |
| 0.5 | [ex_0_5_ros2_control_fuente](ex_0_5_ros2_control_fuente/) | Py + ROS | `mujoco_ros2_control` desde fuente en Release, overlay y sus 370 tests |
| 0.6 | [ex_0_6_tutorial_diag](ex_0_6_tutorial_diag/) (`tutorial_diag`) | Py + ROS | `ros2 run tutorial_diag check`: diagnóstico completo, RTF y FPS, informe Markdown |

<table>
<tr><td align="center" valign="top"><a href="ex_0_1_requisitos/"><img src="ex_0_1_requisitos/img/comprobar_requisitos.png" width="260" alt="0.1 Requisitos"></a><br>0.1 Requisitos</td><td align="center" valign="top"><a href="ex_0_2_paquetes_apt/"><img src="ex_0_2_paquetes_apt/img/mover_brazo.gif" width="260" alt="0.2 Paquetes apt"></a><br>0.2 Paquetes apt</td><td align="center" valign="top"><a href="ex_0_3_entorno_python/"><img src="ex_0_3_entorno_python/img/abrir_menagerie.gif" width="260" alt="0.3 venv y Menagerie"></a><br>0.3 venv y Menagerie</td></tr>
<tr><td align="center" valign="top"><a href="ex_0_4_hola_mujoco/"><img src="ex_0_4_hola_mujoco/img/hola_mujoco.gif" width="260" alt="0.4 Hola MuJoCo (C++)"></a><br>0.4 Hola MuJoCo (C++)</td><td align="center" valign="top"><a href="ex_0_5_ros2_control_fuente/"><img src="ex_0_5_ros2_control_fuente/img/compilar_fuente.png" width="260" alt="0.5 ros2_control desde fuente"></a><br>0.5 ros2_control desde fuente</td><td align="center" valign="top"><a href="ex_0_6_tutorial_diag/"><img src="ex_0_6_tutorial_diag/img/check.png" width="260" alt="0.6 Diagnóstico"></a><br>0.6 Diagnóstico</td></tr>
</table>

Además, [common/tutorial_versions](../common/tutorial_versions/) expone `versions.yaml` a los paquetes colcon.

Plantillas para crear ejemplos nuevos:
- **C++** → `ex_0_4_hola_mujoco` (`ament_cmake`).
- **Python sin ROS** → `ex_0_3_entorno_python`: scripts y `pytest`, **sin colcon y sin `source` de ROS**.
- **Python con ROS** → `ex_0_6_tutorial_diag` (`ament_python`), o `ex_0_2_paquetes_apt` como versión más sencilla.

```bash
# Ejemplos Python sin ROS (solo el venv):
source ~/mujoco_tutorial/.venv/bin/activate
cd ex_0_1_requisitos && python -m pytest

# Paquetes colcon (ROS + venv):
source /opt/ros/rolling/setup.bash && source ~/mujoco_tutorial/.venv/bin/activate
cd ~/mujoco_tutorial
colcon build --base-paths src/mujoco_tutorial
colcon test  --base-paths src/mujoco_tutorial
colcon test-result --verbose
source install/setup.bash
ros2 run tutorial_diag check     # informe_diag_*.md (incluye los pytest de 0.1 y 0.3)
```
