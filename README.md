# Tutorial práctico de MuJoCo + ROS 2

[![CI](https://github.com/docencia-juanscelyg/mujoco_tutorial/actions/workflows/ci.yml/badge.svg)](https://github.com/docencia-juanscelyg/mujoco_tutorial/actions/workflows/ci.yml)

Tutorial para quien desarrolla software de robótica y ya maneja ROS 2 a nivel intermedio: nodos, topics, launch y ros2_control. El objetivo es dominar el simulador **MuJoCo** y su integración con el stack ROS 2: ros2_control, MoveIt 2 y EasyNav.

Cada ejemplo es **código completo que funciona**, acompañado de un README que explica cada componente y de tests que demuestran que hace lo que dice.

<table>
<tr><td align="center" valign="top"><a href="seccion_0_instalacion/README.md"><img src="seccion_0_instalacion/ex_0_2_paquetes_apt/img/mover_brazo.gif" height="128" alt="0 – Instalación"></a><br><a href="seccion_0_instalacion/README.md">0 – Instalación</a></td><td align="center" valign="top"><a href="seccion_1_fundamentos/README.md"><img src="seccion_1_fundamentos/ex_1_5_mjspec/img/generador_escenas.gif" height="128" alt="1 – Fundamentos"></a><br><a href="seccion_1_fundamentos/README.md">1 – Fundamentos</a></td><td align="center" valign="top"><a href="seccion_2_robotica/README.md"><img src="seccion_2_robotica/ex_2_2_cinematica_inversa/img/seguir_circulo_mink.gif" height="128" alt="2 – Robótica sin ROS"></a><br><a href="seccion_2_robotica/README.md">2 – Robótica sin ROS</a></td><td align="center" valign="top"><a href="seccion_3_rosbridge/README.md"><img src="seccion_3_rosbridge/ex_3_2_tf_rviz/img/rviz.gif" height="128" alt="3 – Rosbridge"></a><br><a href="seccion_3_rosbridge/README.md">3 – Rosbridge</a></td></tr>
<tr><td align="center" valign="top"><a href="seccion_4_ros2_control/README.md"><img src="seccion_4_ros2_control/ex_4_1_urdf_a_mjcf/img/trayectoria.gif" height="128" alt="4 – ros2_control"></a><br><a href="seccion_4_ros2_control/README.md">4 – ros2_control</a></td><td align="center" valign="top"><a href="seccion_5_ecosistema/README.md"><img src="seccion_5_ecosistema/ex_5_1_moveit_pick_place/img/pick_place.gif" height="128" alt="5 – MoveIt y EasyNav"></a><br><a href="seccion_5_ecosistema/README.md">5 – MoveIt y EasyNav</a></td><td align="center" valign="top"><a href="seccion_5_ecosistema/README.md"><img src="seccion_5_ecosistema/ex_5_3_turtlebot_easynav/img/navegacion.gif" height="128" alt="5.3 – TurtleBot3 + EasyNav"></a><br><a href="seccion_5_ecosistema/README.md">5.3 – TurtleBot3 + EasyNav</a></td><td align="center" valign="top"><a href="seccion_6_proyecto_final/README.md"><img src="seccion_6_proyecto_final/ex_6_1_go2_trote/img/paseo.gif" height="128" alt="6 – Go2 trotando"></a><br><a href="seccion_6_proyecto_final/README.md">6 – Go2 trotando</a></td></tr>
</table>

## Contenido

[N] núcleo · [O] opcional

| Sección | Contenido |
|---|---|
| [0 – Instalación](seccion_0_instalacion/) | Requisitos, apt, venv, workspace C++, mujoco_ros2_control desde fuente, diagnóstico `tutorial_diag` |
| [1 – Fundamentos de MuJoCo](seccion_1_fundamentos/) | Bucle de simulación, MJCF, actuadores y sensores, contactos [O], MjSpec |
| [2 – Robótica sin ROS](seccion_2_robotica/) | FK y jacobianos, IK (mink / DLS), control articular, espacio operacional [O], cámaras |
| [3 – Rosbridge propio](seccion_3_rosbridge/) | Nodo simulador y /clock, joint_states y TF, sensores, servicios [O] |
| [4 – ros2_control a fondo](seccion_4_ros2_control/) | mujoco_ros2_control, interfaces de mando, controlador propio, plugin [O] |
| [5 – Ecosistema ROS](seccion_5_ecosistema/) | MoveIt 2, MoveIt Servo [O], TurtleBot3 + EasyNav, rosbag2 [O] |
| [6 – Proyecto final](seccion_6_proyecto_final/) | Cuadrúpedo Go2 trotando con `/cmd_vel` (Raibert + IK analítica + compensación de gravedad) |

## Cómo está organizado cada ejemplo

Cada ejemplo `ex_<seccion>_<num>_<nombre>` contiene:

- `README.md`, con siempre las mismas secciones:
  - *Qué aprenderás*, *Requisitos previos*, *Ejecutarlo* y *Salida esperada*;
  - *Estructura* (árbol de ficheros);
  - *Recorrido por los componentes*: qué hace cada fichero, función, launch o modelo, y cómo;
  - *Cómo funciona por dentro*, *Tests*, *Problemas frecuentes* y *Para saber más*.
- El código del ejemplo, con comentarios que lo explican bloque a bloque.
- `test/`: tests unitarios y de integración que lo validan.

Hay dos tipos de ejemplo:

**Python sin ROS** (p. ej. 0.1, 0.3): scripts normales, **sin colcon y sin `source` de ROS**. Solo hace falta el venv:
```bash
source ~/mujoco_tutorial/.venv/bin/activate
cd ~/mujoco_tutorial/src/mujoco_tutorial/seccion_0_instalacion/ex_0_3_entorno_python
python abrir_menagerie.py
python -m pytest
```

**C++ o con ROS** (p. ej. 0.2, 0.4): paquetes colcon.
```bash
cd ~/mujoco_tutorial
source /opt/ros/rolling/setup.bash && source .venv/bin/activate
colcon build --base-paths src/mujoco_tutorial --packages-up-to ex_0_4_hola_mujoco   # con el venv activado
colcon test  --base-paths src/mujoco_tutorial --packages-select ex_0_4_hola_mujoco
colcon test-result --test-result-base build/ex_0_4_hola_mujoco --verbose
```

## Plataforma

| | |
|---|---|
| Sistema | Ubuntu 26.04 nativo. WSL2 no está soportado oficialmente y Docker no se usa |
| ROS 2 | Rolling, instalado por apt |
| MuJoCo (C) | `mujoco_vendor` → `mujoco::mujoco` |
| MuJoCo (Python) | venv con `--system-site-packages`, con la misma versión exacta que el vendor |

Todas las versiones están en [versions.yaml](versions.yaml). Empieza por [docs/instalacion.md](docs/instalacion.md). Si algo falla, consulta [docs/FAQ.md](docs/FAQ.md).

## ¿Está todo listo?

Al terminar la sección 0, `ros2 run tutorial_diag check` comprueba la instalación completa y genera un informe Markdown con el veredicto `LISTO` o `NO LISTO`.

## Integración continua

Con cada push a `main`, cada pull request hacia `main` y cada noche, [GitHub Actions](.github/workflows/ci.yml) comprueba el tutorial en Ubuntu 26.04 con ROS 2 Rolling:

| Trabajo | Cuándo | Qué comprueba |
|---|---|---|
| `documentacion` | Push y PR a `main`, cada noche y a mano | Convenciones de los README (`tools/revisar_readmes.py`) y sintaxis de los diagramas Mermaid |
| `ejemplos-sin-ros` | Push y PR a `main`, cada noche y a mano | Los tests de los ejemplos Python sin ROS, en un entorno sin ROS (`tools/tests_sin_ros.py`) |
| `workspace` | Push y PR a `main`, cada noche y a mano | Compila todo el workspace, pasa `colcon test` y `tutorial_diag check --ci` |

Los runners no tienen GPU: los tests de render usan EGL por software y los marcados `solo_local` se omiten. La ejecución nocturna detecta a tiempo los cambios de Rolling que rompen algo.
