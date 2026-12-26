[← Volver al índice del tutorial](../README.md)

# Sección 5 – Ecosistema ROS sobre MuJoCo

Con MuJoCo como simulador funcionan las mismas herramientas de ROS 2 que en el robot real:
- planificación de movimiento con **MoveIt 2**;
- teleoperación con **MoveIt Servo**;
- navegación con **EasyNav**;
- grabación y análisis con **rosbag2**.

Cada ejemplo integra una de ellas, con las piezas de las secciones anteriores: `MjSpec` (1.5), nodos simuladores propios (sección 3) y `mujoco_ros2_control` (sección 4).

| Ej. | Carpeta | Tipo | Qué muestra |
|---|---|---|---|
| 5.1 | [ex_5_1_moveit_pick_place](ex_5_1_moveit_pick_place/) | C++ (colcon) | Panda de Menagerie adaptado con MjSpec al compilar + MoveIt 2 (OMPL, cartesiano, escena de colisión, attach). Pick & place con agarre por rozamiento: cubo a 5.6 mm del destino |
| 5.2 [O] | [ex_5_2_moveit_servo](ex_5_2_moveit_servo/) | Python (colcon) | MoveIt Servo: twists a 100 Hz, seguimiento < 7 % de error y parada a 14 mm de la mesa. Limitación: la escala por colisión no mira la dirección |
| 5.3 | [ex_5_3_turtlebot_easynav](ex_5_3_turtlebot_easynav/) | Python (colcon) | TurtleBot3 de ROBOTIS en la escena del 1.5, mapa generado desde MuJoCo y EasyNav (AMCL, A*, RPP). 3 waypoints sin colisiones, error de localización medio de 1.2 cm |
| 5.4 [O] | [ex_5_4_rosbag_analisis](ex_5_4_rosbag_analisis/) | Python (colcon) | `ros2 bag record` + `rosbag2_py`: simulación frente a un robot "real" emulado. Retardo de 30 ms, ruido y error de modelo recuperados |

<table>
<tr><td align="center" valign="top"><a href="ex_5_1_moveit_pick_place/"><img src="ex_5_1_moveit_pick_place/img/pick_place.gif" width="260" alt="5.1 MoveIt pick & place"></a><br>5.1 MoveIt pick & place</td><td align="center" valign="top"><a href="ex_5_2_moveit_servo/"><img src="ex_5_2_moveit_servo/img/servo.gif" width="260" alt="5.2 MoveIt Servo"></a><br>5.2 MoveIt Servo</td><td align="center" valign="top"><a href="ex_5_3_turtlebot_easynav/"><img src="ex_5_3_turtlebot_easynav/img/navegacion.gif" width="260" alt="5.3 TurtleBot3 + EasyNav"></a><br>5.3 TurtleBot3 + EasyNav</td></tr>
<tr><td align="center" valign="top"><a href="ex_5_4_rosbag_analisis/"><img src="ex_5_4_rosbag_analisis/img/comparacion.png" width="260" alt="5.4 rosbag2"></a><br>5.4 rosbag2</td></tr>
</table>

[N] núcleo · [O] opcional

```bash
cd ~/mujoco_tutorial
source /opt/ros/rolling/setup.bash && source .venv/bin/activate
colcon build --base-paths src/mujoco_tutorial --packages-up-to \
    ex_5_1_moveit_pick_place ex_5_2_moveit_servo ex_5_3_turtlebot_easynav ex_5_4_rosbag_analisis
source install/setup.bash
colcon test --base-paths src/mujoco_tutorial --packages-select \
    ex_5_1_moveit_pick_place ex_5_2_moveit_servo ex_5_3_turtlebot_easynav ex_5_4_rosbag_analisis
```

Dependencias que no hay por apt en Rolling y se clonan en `src/Thirdparty`, con los commits de `versions.yaml`: solo las del 5.3, EasyNav, `easynav_plugins`, `yaets` (solo hay apt para Lyrical) y `robotis_mujoco_menagerie` (modelos, no es un paquete ROS).

Las clona todas, en el commit fijado, [`tools/clonar_terceros.py`](../tools/clonar_terceros.py) (es lo mismo que hace el CI):
```bash
python3 ~/mujoco_tutorial/src/mujoco_tutorial/tools/clonar_terceros.py
```

MoveIt 2, MoveIt Servo y los recursos del Panda (`moveit_resources_panda_*`) están por apt y los instala `rosdep install`. Los GIF los genera `tools/capturar_ros.py`:
- 5.1 y 5.2: reproducción de `/joint_states` reales;
- 5.3: captura de RViz.

La figura del 5.4 la genera el propio `analizar_bags`.
