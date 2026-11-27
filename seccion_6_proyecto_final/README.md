[← Volver al índice del tutorial](../README.md)

# Sección 6 – Proyecto final

Un ejemplo integrador que reúne lo visto en el tutorial en un robot más exigente.

| Ej. | Carpeta | Tipo | Qué muestra |
|---|---|---|---|
| 6.1 | [ex_6_1_go2_trote](ex_6_1_go2_trote/) | C++ (colcon) | Unitree Go2 de Menagerie trotando según `/cmd_vel`: trote con heurística de Raibert (adaptado de [gaitos](https://github.com/juanscelyg/gaitos)), IK analítica de pata, PD + compensación de gravedad con `mj_jac`. 1.8 m en 6 s y 2.8 rad en curva sin caerse |

<table>
<tr><td align="center" valign="top"><a href="ex_6_1_go2_trote/"><img src="ex_6_1_go2_trote/img/paseo.gif" width="260" alt="6.1 Go2 trotando"></a><br>6.1 Go2 trotando</td></tr>
</table>

Piezas de secciones anteriores que reutiliza:
- `MjSpec` y Menagerie, con MJCF generado al compilar (1.5, 2.2, 5.1);
- jacobianos (2.1);
- control articular y gravedad (2.3);
- nodo simulador con `/clock`, `/joint_states`, `/odom` y TF (3.1, 3.2);
- visor GLFW (1.1).

```bash
cd ~/mujoco_tutorial
source /opt/ros/rolling/setup.bash && source .venv/bin/activate
colcon build --base-paths src/mujoco_tutorial --packages-up-to ex_6_1_go2_trote
colcon test  --base-paths src/mujoco_tutorial --packages-select ex_6_1_go2_trote
source install/setup.bash
ros2 launch ex_6_1_go2_trote go2.launch.py
ros2 run teleop_twist_keyboard teleop_twist_keyboard        # otra terminal
```

Por dónde seguir:
- un manipulador móvil (el Panda del 5.1 sobre una base con EasyNav del 5.3);
- control predictivo (MPC) del cuadrúpedo;
- locomoción aprendida con MJX.
