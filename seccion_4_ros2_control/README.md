[← Volver al índice del tutorial](../README.md)

# Sección 4 – ros2_control a fondo

`mujoco_ros2_control` convierte MuJoCo en el *hardware* de ros2_control: los mismos controladores y la misma configuración que en el robot real. Esta sección recorre el flujo completo:
- de un URDF a un MJCF simulable;
- las interfaces de mando y su relación con los actuadores de MuJoCo;
- cómo escribir un controlador propio;
- cómo ampliar la simulación con plugins.

| Ej. | Carpeta | Tipo | Qué muestra |
|---|---|---|---|
| 4.1 | [ex_4_1_urdf_a_mjcf](ex_4_1_urdf_a_mjcf/) | launch + config (colcon) | URDF/xacro con `<ros2_control>` → MJCF con el conversor oficial; `joint_trajectory_controller` por acción (error 0.004 rad) |
| 4.2 | [ex_4_2_interfaces_mando](ex_4_2_interfaces_mando/) | C++ (colcon) | Actuadores `motor` + PID del plugin; cambio en caliente posición ↔ esfuerzo con `switch_controller` (6 ms) |
| 4.3 | [ex_4_3_controlador_impedancia](ex_4_3_controlador_impedancia/) | C++ plugin (colcon) | Controlador propio de impedancia articular; en equilibrio K·Δq = g(q) con error 0.00 % |
| 4.4 [O] | [ex_4_4_plugin_fuerza](ex_4_4_plugin_fuerza/) | C++ plugin (colcon) | Plugin de `mujoco_ros2_control`: sensor F/T de muñeca como `WrenchStamped` (error < 0.05 %) |

<table>
<tr><td align="center" valign="top"><a href="ex_4_1_urdf_a_mjcf/"><img src="ex_4_1_urdf_a_mjcf/img/trayectoria.gif" width="260" alt="4.1 URDF → MJCF"></a><br>4.1 URDF → MJCF</td><td align="center" valign="top"><a href="ex_4_2_interfaces_mando/"><img src="ex_4_2_interfaces_mando/img/cambiar_modo.gif" width="260" alt="4.2 Interfaces de mando"></a><br>4.2 Interfaces de mando</td><td align="center" valign="top"><a href="ex_4_3_controlador_impedancia/"><img src="ex_4_3_controlador_impedancia/img/impedancia.gif" width="260" alt="4.3 Controlador de impedancia"></a><br>4.3 Controlador de impedancia</td></tr>
<tr><td align="center" valign="top"><a href="ex_4_4_plugin_fuerza/"><img src="ex_4_4_plugin_fuerza/img/fuerza.gif" width="260" alt="4.4 Plugin F/T"></a><br>4.4 Plugin F/T</td></tr>
</table>

[N] núcleo · [O] opcional

```bash
cd ~/mujoco_tutorial
source /opt/ros/rolling/setup.bash && source .venv/bin/activate
colcon build --base-paths src/mujoco_tutorial --packages-up-to ex_4_3_controlador_impedancia ex_4_4_plugin_fuerza
colcon test  --base-paths src/mujoco_tutorial --packages-select ex_4_1_urdf_a_mjcf ex_4_2_interfaces_mando ex_4_3_controlador_impedancia ex_4_4_plugin_fuerza
source install/setup.bash
ros2 launch ex_4_1_urdf_a_mjcf brazo.launch.py
```
Requiere `mujoco_ros2_control` compilado desde fuente ([ejemplo 0.5](../seccion_0_instalacion/ex_0_5_ros2_control_fuente/)) y, para regenerar MJCF, `trimesh` y `obj2mjcf` en el venv (`versions.yaml`). Los GIF se generan con `tools/capturar_ros.py`: el visor Simulate usa Wayland y no se puede capturar, así que se graba `/joint_states` real y se reproduce en el mismo MJCF.
