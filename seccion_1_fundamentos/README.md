[← Volver al índice del tutorial](../README.md)

# Sección 1 – Fundamentos de MuJoCo

Las piezas básicas de cualquier simulación con MuJoCo, todavía sin ROS: el bucle de simulación, el formato MJCF, actuadores y sensores, contactos e integradores, y la edición de modelos desde código. Cada ejemplo valida lo que hace con un número: frente a la teoría, frente a una fórmula o con un error RMS.

| Ej. | Carpeta | Tipo | Qué muestra |
|---|---|---|---|
| 1.1 | [ex_1_1_bucle_simulacion](ex_1_1_bucle_simulacion/) | Py sin ROS + C++ (colcon) | `MjModel` → `MjData` → `mj_step`. Periodo del péndulo vs teoría exacta (error ~1e-10). Visor en tiempo real (Python pasivo y C++ con GLFW) |
| 1.2 | [ex_1_2_mjcf](ex_1_2_mjcf/) | Py sin ROS | Brazo de 2 GDL escrito desde cero: defaults, inercias calculadas vs `<inertial>`, sites, keyframes. Cinemática directa vs fórmula |
| 1.3 | [ex_1_3_actuadores_sensores](ex_1_3_actuadores_sensores/) | C++ (colcon) | Actuadores motor, posición y velocidad. Encoder e IMU con ruido y sesgo; filtro complementario y paso bajo |
| 1.4 [O] | [ex_1_4_contactos](ex_1_4_contactos/) | Py sin ROS | Caja en rampa: ley de Coulomb y reptado del contacto blando. Integradores: precisión vs estabilidad |
| 1.5 | [ex_1_5_mjspec](ex_1_5_mjspec/) | Py sin ROS | Escenas aleatorias con `MjSpec`, `attach` de un robot y `mj_geomDistance` (se reutiliza en 5.3) |

<table>
<tr><td align="center" valign="top"><a href="ex_1_1_bucle_simulacion/"><img src="ex_1_1_bucle_simulacion/img/visor_pendulo.gif" width="260" alt="1.1 Bucle de simulación"></a><br>1.1 Bucle de simulación</td><td align="center" valign="top"><a href="ex_1_2_mjcf/"><img src="ex_1_2_mjcf/img/cinematica_directa.gif" width="260" alt="1.2 MJCF"></a><br>1.2 MJCF</td><td align="center" valign="top"><a href="ex_1_3_actuadores_sensores/"><img src="ex_1_3_actuadores_sensores/img/senales.png" width="260" alt="1.3 Actuadores y sensores"></a><br>1.3 Actuadores y sensores</td></tr>
<tr><td align="center" valign="top"><a href="ex_1_4_contactos/"><img src="ex_1_4_contactos/img/caja_rampa.gif" width="260" alt="1.4 Contactos"></a><br>1.4 Contactos</td><td align="center" valign="top"><a href="ex_1_5_mjspec/"><img src="ex_1_5_mjspec/img/generador_escenas.gif" width="260" alt="1.5 MjSpec"></a><br>1.5 MjSpec</td></tr>
</table>

[N] núcleo · [O] opcional

```bash
# Ejemplos Python sin ROS (solo el venv), p. ej.:
source ~/mujoco_tutorial/.venv/bin/activate
cd ex_1_2_mjcf && python -m pytest

# Paquetes C++ (1.1 cpp/ y 1.3):
cd ~/mujoco_tutorial
source /opt/ros/rolling/setup.bash && source .venv/bin/activate
colcon build --base-paths src/mujoco_tutorial --packages-up-to ex_1_1_bucle_simulacion ex_1_3_actuadores_sensores
colcon test  --base-paths src/mujoco_tutorial --packages-select ex_1_1_bucle_simulacion ex_1_3_actuadores_sensores
```
Los paquetes C++ de esta sección reutilizan la librería del [ejemplo 0.4](../seccion_0_instalacion/ex_0_4_hola_mujoco/) (`ModelPtr`, `cargar_modelo`).
