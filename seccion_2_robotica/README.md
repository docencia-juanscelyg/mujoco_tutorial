[← Volver al índice del tutorial](../README.md)

# Sección 2 – Robótica con MuJoCo (sin ROS)

Las herramientas clásicas de la robótica de manipuladores, programadas directamente sobre MuJoCo: cinemática directa e inversa, control articular y en espacio operacional, y percepción con cámaras. Todo se valida con números: frente a la teoría, frente a una fórmula o con un criterio de error.

| Ej. | Carpeta | Tipo | Qué muestra |
|---|---|---|---|
| 2.1 | [ex_2_1_jacobianos](ex_2_1_jacobianos/) | C++ (colcon) | `mj_jacSite` frente a diferencias finitas y frente a la solución analítica (error 4e-16). Singularidades y manipulabilidad |
| 2.2 | [ex_2_2_cinematica_inversa](ex_2_2_cinematica_inversa/) | Py sin ROS + C++ (colcon) | IK siguiendo un círculo con error < 5 mm: mink con el Panda (Python) y DLS propia (C++) |
| 2.3 | [ex_2_3_control_articular](ex_2_3_control_articular/) | C++ (colcon) | PD, PD + gravedad y par calculado: sobreoscilación y establecimiento (0.585 s, igual a la teoría) |
| 2.4 [O] | [ex_2_4_espacio_operacional](ex_2_4_espacio_operacional/) | Py sin ROS | Control híbrido fuerza/posición en espacio operacional: 10 N contra una pared (± 3 mN) |
| 2.5 | [ex_2_5_camaras](ex_2_5_camaras/) | Py sin ROS | Render RGB + profundidad, segmentación y retroproyección: cubo localizado con error < 2 mm |

<table>
<tr><td align="center" valign="top"><a href="ex_2_1_jacobianos/"><img src="ex_2_1_jacobianos/img/manipulabilidad.gif" width="260" alt="2.1 Jacobianos"></a><br>2.1 Jacobianos</td><td align="center" valign="top"><a href="ex_2_2_cinematica_inversa/"><img src="ex_2_2_cinematica_inversa/img/seguir_circulo_mink.gif" width="260" alt="2.2 Cinemática inversa"></a><br>2.2 Cinemática inversa</td><td align="center" valign="top"><a href="ex_2_3_control_articular/"><img src="ex_2_3_control_articular/img/comparar_controladores.gif" width="260" alt="2.3 Control articular"></a><br>2.3 Control articular</td></tr>
<tr><td align="center" valign="top"><a href="ex_2_4_espacio_operacional/"><img src="ex_2_4_espacio_operacional/img/empujar_pared.gif" width="260" alt="2.4 Espacio operacional"></a><br>2.4 Espacio operacional</td><td align="center" valign="top"><a href="ex_2_5_camaras/"><img src="ex_2_5_camaras/img/localizar_cubo.png" width="260" alt="2.5 Cámaras"></a><br>2.5 Cámaras</td></tr>
</table>

[N] núcleo · [O] opcional

```bash
# Ejemplos Python sin ROS (solo el venv), p. ej.:
source ~/mujoco_tutorial/.venv/bin/activate
cd ex_2_5_camaras && python -m pytest

# Paquetes C++ (2.1, 2.2 cpp/, 2.3):
cd ~/mujoco_tutorial
source /opt/ros/rolling/setup.bash && source .venv/bin/activate
colcon build --base-paths src/mujoco_tutorial --packages-up-to ex_2_2_cinematica_inversa ex_2_3_control_articular
colcon test  --base-paths src/mujoco_tutorial --packages-select ex_2_1_jacobianos ex_2_2_cinematica_inversa ex_2_3_control_articular
```
El 2.2 en C++ reutiliza el modelo y los jacobianos del 2.1 (`find_package(ex_2_1_jacobianos)`). La escena de la cámara del 2.5 se reutiliza en el 3.3.
