[← Volver al índice del tutorial](../README.md)

# Sección 3 – Rosbridge propio

Antes de usar `mujoco_ros2_control` (sección 4) conviene construir el rosbridge a mano: un nodo que simula a paso fijo y publica `/clock`, el estado de las joints, TF y los sensores en mensajes estándar, y que acepta mandos y servicios. Así queda claro qué hace cualquier integración MuJoCo–ROS por dentro.

| Ej. | Carpeta | Tipo | Qué muestra |
|---|---|---|---|
| 3.1 | [ex_3_1_nodo_simulador](ex_3_1_nodo_simulador/) | C++ (colcon) | Nodo simulador: física a 1 kHz determinista, `/clock`, `/joint_states` a 100 Hz con sellos exactos, mandos |
| 3.2 | [ex_3_2_tf_rviz](ex_3_2_tf_rviz/) | C++ (colcon) | URDF + `robot_state_publisher` + RViz; TF del URDF frente al de MuJoCo con error de 10⁻¹⁶ m |
| 3.3 | [ex_3_3_sensores_ros](ex_3_3_sensores_ros/) | Py + ROS (colcon) | `Imu`, `Image`, `CameraInfo` y `LaserScan` desde MuJoCo; un detector RGB-D localiza el cubo del 2.5 a < 1 cm |
| 3.4 [O] | [ex_3_4_servicios_sim](ex_3_4_servicios_sim/) | Py + ROS (colcon) | Servicios `reiniciar`, `pausar` y `anadir_objeto`; `MjSpec.recompile` en caliente |

<table>
<tr><td align="center" valign="top"><a href="ex_3_1_nodo_simulador/"><img src="ex_3_1_nodo_simulador/img/simulador.gif" width="260" alt="3.1 Nodo simulador"></a><br>3.1 Nodo simulador</td><td align="center" valign="top"><a href="ex_3_2_tf_rviz/"><img src="ex_3_2_tf_rviz/img/rviz.gif" width="260" alt="3.2 TF y RViz"></a><br>3.2 TF y RViz</td><td align="center" valign="top"><a href="ex_3_3_sensores_ros/"><img src="ex_3_3_sensores_ros/img/rviz.gif" width="260" alt="3.3 Sensores ROS"></a><br>3.3 Sensores ROS</td></tr>
<tr><td align="center" valign="top"><a href="ex_3_4_servicios_sim/"><img src="ex_3_4_servicios_sim/img/servicios.gif" width="260" alt="3.4 Servicios"></a><br>3.4 Servicios</td></tr>
</table>

[N] núcleo · [O] opcional

```bash
cd ~/mujoco_tutorial
source /opt/ros/rolling/setup.bash && source .venv/bin/activate
colcon build --base-paths src/mujoco_tutorial --packages-up-to ex_3_2_tf_rviz ex_3_3_sensores_ros ex_3_4_servicios_sim
colcon test  --base-paths src/mujoco_tutorial --packages-select ex_3_1_nodo_simulador ex_3_2_tf_rviz ex_3_3_sensores_ros ex_3_4_servicios_sim
source install/setup.bash
ros2 launch ex_3_2_tf_rviz rviz.launch.py
```
Lecciones de esta sección que aparecen en proyectos reales, todas en la [FAQ](../docs/FAQ.md):
- `mj_step` deja las magnitudes derivadas un paso atrás;
- `robot_state_publisher` publica `/tf` a 20 Hz por defecto;
- la imagen RGB y la de profundidad hay que emparejarlas por sello.
