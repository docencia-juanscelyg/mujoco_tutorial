[← Volver a la Sección 2 – Robótica con MuJoCo (sin ROS)](../README.md)

# Ejemplo 2.2 – Cinemática inversa: seguir un círculo

> **Tipo de ejemplo:** doble.
> - `python/`: Python **sin ROS**, con [mink](https://github.com/kevinzakka/mink) y el Panda de Menagerie.
> - `cpp/`: paquete colcon `ament_cmake` con una IK propia por mínimos cuadrados amortiguados (DLS) sobre el brazo RRR del [ejemplo 2.1](../ex_2_1_jacobianos/).

La cinemática inversa (IK) busca las posiciones articulares q que llevan el efector a una pose. Aquí el efector debe recorrer un círculo de 10 cm de radio con un error **menor de 5 mm**. Se resuelve de dos formas:
- **mink**: IK como optimización (QP) con varias tareas y límites. Es la herramienta práctica para robots redundantes como el Panda, de 7 GDL.
- **DLS escrita a mano en C++**: muestra qué hay dentro de un paso de IK y por qué hace falta amortiguar cerca de las singularidades.

## Qué aprenderás
- IK diferencial: Δq a partir del jacobiano y del error de posición.
- DLS / Levenberg-Marquardt: Δq = Jᵀ(JJᵀ + λ²I)⁻¹e, y el papel de λ en las singularidades.
- IK por tareas con mink: `FrameTask`, `PostureTask` (redundancia), `ConfigurationLimit` y `solve_ik`.
- A añadir un *site* a un modelo de Menagerie con `MjSpec`.
- La diferencia entre resolver la IK (cinemática) y que el robot la siga (dinámica con servos).

## Requisitos previos
[Ejemplo 2.1](../ex_2_1_jacobianos/) (jacobianos), compilado para la parte C++, y el venv con `mink` (ejemplo 0.3).

## Ejecutarlo

**Python** (solo el venv):
```bash
source ~/mujoco_tutorial/.venv/bin/activate
cd ~/mujoco_tutorial/src/mujoco_tutorial/seccion_2_robotica/ex_2_2_cinematica_inversa/python
python seguir_circulo_mink.py            # modos cinemático y dinámico
python seguir_circulo_mink.py --visor    # el Panda dibujando el círculo
```

**C++:**
```bash
cd ~/mujoco_tutorial
source /opt/ros/rolling/setup.bash && source .venv/bin/activate
colcon build --base-paths src/mujoco_tutorial --packages-up-to ex_2_2_cinematica_inversa
source install/setup.bash
ros2 run ex_2_2_cinematica_inversa seguir_circulo_dls
ros2 run ex_2_2_cinematica_inversa seguir_circulo_dls --lambda 0.01
```

## Salida esperada
El Panda en el visor (modo dinámico) recorriendo el círculo con la pinza:

![seguir_circulo_mink](img/seguir_circulo_mink.gif)

```
$ python seguir_circulo_mink.py
Círculo r=0.1 m, periodo 4.0 s, IK a 100 Hz (2.ª vuelta)
 cinemático: error máximo=0.77 mm  RMS=0.37 mm
   dinámico: error máximo=21.62 mm  RMS=16.28 mm

$ ros2 run ex_2_2_cinematica_inversa seguir_circulo_dls
Círculo r=0.10 m, periodo 4.0 s, 2 vueltas a 100 Hz, λ=0.050
error máximo=1.55e-07 mm  RMS=8.00e-08 mm

Objetivo fuera de alcance (brazo casi estirado, q3=0.01):
  λ=0.00  ‖Δq‖=29.557 rad
  λ=0.01  ‖Δq‖=0.822 rad
  λ=0.05  ‖Δq‖=0.034 rad
```
- La IK cumple sobradamente el criterio de 5 mm.
- En el modo **dinámico** los servos de posición del Panda van unos 2 cm por detrás: seguir bien una trayectoria exige control dinámico (ejemplo 2.3).
- Cerca de la singularidad, la pseudoinversa (λ = 0) pide un paso de 30 rad; con λ = 0.05 el paso se queda en 0.03 rad.

## Estructura del ejemplo
```
ex_2_2_cinematica_inversa/
├── img/seguir_circulo_mink.gif
├── python/                          # Python sin ROS (COLCON_IGNORE)
│   ├── seguir_circulo_mink.py
│   ├── pytest.ini  COLCON_IGNORE
│   └── test/test_seguir_circulo.py
└── cpp/                             # paquete colcon ex_2_2_cinematica_inversa
    ├── CMakeLists.txt  package.xml
    ├── include/ex_2_2_cinematica_inversa/dls.hpp
    ├── src/
    │   ├── dls.cpp                  # paso DLS, resolver, círculo
    │   └── seguir_circulo_dls.cpp   # ejecutable
    ├── launch/seguir_circulo_dls.launch.py
    └── test/
        ├── test_unit_dls.cpp
        └── test_seguir_circulo_dls.launch.py
```

## Recorrido por los componentes

### `python/seguir_circulo_mink.py`
| Elemento | Qué hace | Cómo |
|---|---|---|
| `cargar_panda()` | Panda de Menagerie con un site `tcp` | `MjSpec.from_file`, `spec.body("hand").add_site(pos=[0, 0, 0.1034])` y `compile()` |
| `SeguidorCirculo.__init__` | Define el problema de IK | `mink.Configuration(modelo)`, que tiene su propio `MjData`; `FrameTask("tcp", "site", position_cost=1, orientation_cost=0.5)`; `PostureTask(cost=1e-2)`; `ConfigurationLimit` |
| `reiniciar(datos)` | Keyframe `home`, orientación a mantener y centro del círculo | `mj_resetDataKeyframe`, `configuracion.update(qpos)` y `postura.set_target_from_configuration` |
| `objetivo(t)` | Punto del círculo en el plano YZ | Pasa por la posición inicial del TCP en t = 0 |
| `paso(t)` | Una iteración de IK a 100 Hz | `tarea_tcp.set_target(SE3)`, `v = solve_ik(config, tareas, dt, solver="daqp", limits)` y `integrate_inplace(v, dt)` |
| `seguir(modelo, dinamico)` | Recorre 2 vueltas y mide el error de la 2.ª | **Cinemático**: el TCP de la configuración de mink. **Dinámico**: `ctrl[:7] = q` y `mj_step` hasta t; el TCP del `MjData` simulado |

El Panda tiene 7 GDL para 6 restricciones de pose: hay infinitas soluciones. `PostureTask`, con coste bajo, elige la más parecida a `home` y evita que el brazo derive por el espacio nulo.

### `cpp/include/.../dls.hpp` y `cpp/src/dls.cpp`
| Función | Descripción |
|---|---|
| `paso_dls(Jp, e, λ)` | A = JJᵀ + λ²I; y = A⁻¹e con `mju_cholFactor` / `mju_cholSolve` (Cholesky de MuJoCo); Δq = Jᵀy |
| `resolver(m, d, q, objetivo, op)` | `op.iteraciones` pasos: jacobiano y posición con las funciones del 2.1, paso limitado a `paso_maximo` (0.2 rad) y q recortada a `jnt_range` |
| `punto_circulo(c, r, T, t)` | Círculo en el plano vertical XZ |
| `OpcionesDls` | `lambda` = 0.05 m, `iteraciones` = 5, `paso_maximo` = 0.2 rad |

### `cpp/src/seguir_circulo_dls.cpp`
Lleva el brazo al inicio del círculo (50 iteraciones) y lo recorre dos veces a 100 Hz, partiendo siempre de la q anterior (*warm start*). Después compara el tamaño del paso con λ = 0, 0.01 y 0.05 frente a un objetivo fuera de alcance con el codo casi estirado.

### `cpp/CMakeLists.txt` y `cpp/package.xml`
Dependen de `ex_2_1_jacobianos`: `find_package(ex_2_1_jacobianos)` y `ex_2_1_jacobianos::ex_2_1_jacobianos_lib` aportan el modelo y los jacobianos. Así se encadenan ejemplos sin duplicar código.

## Cómo funciona por dentro: pseudoinversa frente a DLS
```mermaid
flowchart LR
    E["error e (m)"] --> DQ["Δq = Jᵀ (J Jᵀ + λ² I)⁻¹ e"]
    DQ --> U["q ← q + Δq"]
    U --> FK["FK: nuevo error"]
    FK -->|"repetir"| E
    DQ -.-> SV
    subgraph SV["Ganancia por valor singular σᵢ de J"]
        PI["pseudoinversa: 1/σᵢ<br>(∞ si σᵢ → 0)"]
        DLS["DLS: σᵢ/(σᵢ² + λ²)<br>(≤ 1/2λ)"]
    end
```
DLS sacrifica exactitud cerca de la singularidad a cambio de pasos acotados. mink resuelve un problema parecido (mínimos cuadrados con amortiguamiento `lm_damping`), pero como QP: puede añadir límites articulares y de velocidad como restricciones duras.

## Tests
```bash
cd python && python -m pytest                    # Python
colcon test --base-paths src/mujoco_tutorial --packages-select ex_2_2_cinematica_inversa
```
| Test | Qué verifica |
|---|---|
| `test_seguir_circulo.py` | El site `tcp` existe. El objetivo es un círculo de radio 0.1 en el plano YZ. **IK cinemática: error máximo < 5 mm**. Con dinámica el error es mayor (retraso de los servos) pero < 5 cm. El script imprime cinemático < 5 mm |
| `test_unit_dls` | Con λ = 0, J·Δq = e (exacto). `resolver` alcanza un punto con error < 0.1 mm. **Círculo con error máximo < 5 mm**. Cerca de la singularidad, ‖Δq‖ con λ = 0 > 10 veces el de λ = 0.05, y este < 1 rad |
| `test_seguir_circulo_dls.launch.py` | El binario: error < 5 mm y λ = 0 frente a 0.05 con más de 10 veces de diferencia |

## Problemas frecuentes
| Síntoma | Causa y solución |
|---|---|
| `mink.exceptions.NotWithinConfigurationLimits` | La q inicial está fuera de rango: parte de un keyframe válido |
| `solve_ik` sin solver | `qpsolvers` necesita un backend: `daqp` se instala con mink |
| El brazo «se retuerce» siguiendo el círculo | Falta la `PostureTask` (redundancia libre) |
| La IK con λ = 0 da saltos enormes | Singularidad: usa λ > 0 (DLS) |

## Para saber más
- [mink](https://github.com/kevinzakka/mink) y sus ejemplos.
- S. R. Buss, *Introduction to Inverse Kinematics with Jacobian Transpose, Pseudoinverse and Damped Least Squares*, 2004.
- Siciliano et al., *Robotics*, cap. 3.7 (inversión del jacobiano).
