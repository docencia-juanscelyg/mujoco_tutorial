[← Volver a la Sección 2 – Robótica con MuJoCo (sin ROS)](../README.md)

# Ejemplo 2.1 – Cinemática directa y jacobianos

> **Tipo de ejemplo:** paquete colcon `ament_cmake` (C++).

El jacobiano J(q) relaciona las velocidades articulares con la velocidad del efector, v = Jp·q̇ y ω = Jr·q̇. Es la base de la cinemática inversa (2.2), del control en espacio operacional (2.4) y del cálculo de fuerzas en el efector. MuJoCo lo calcula con `mj_jacSite`. Este ejemplo lo obtiene de tres formas en un brazo espacial RRR y comprueba que coinciden. Así queda claro qué calcula exactamente MuJoCo, en qué marco y con qué precisión.

## Qué aprenderás
- Cinemática directa con `mj_kinematics` y la posición/orientación de un site (`site_xpos`, `site_xmat`).
- El jacobiano de MuJoCo (`mj_jacSite`): qué necesita calculado antes (`mj_kinematics` + `mj_comPos`) y en qué marco está (mundo).
- A validarlo con **diferencias finitas**, incluida la parte de rotación (Ṙ·Rᵀ = [ω]×).
- A derivar el jacobiano analítico de un brazo RRR.
- **Singularidades**: la manipulabilidad de Yoshikawa w = √det(J·Jᵀ) se anula con el codo estirado.

## Requisitos previos
Sección 1 completa, sobre todo los ejemplos [1.1](../../seccion_1_fundamentos/ex_1_1_bucle_simulacion/) y [1.2](../../seccion_1_fundamentos/ex_1_2_mjcf/).

## Compilarlo
```bash
cd ~/mujoco_tutorial
source /opt/ros/rolling/setup.bash && source .venv/bin/activate
colcon build --base-paths src/mujoco_tutorial --packages-up-to ex_2_1_jacobianos
source install/setup.bash
```

## Ejecutarlo
```bash
ros2 run ex_2_1_jacobianos comparar_jacobianos          # 1000 configuraciones aleatorias
ros2 run ex_2_1_jacobianos comparar_jacobianos 200
python -m mujoco.viewer --mjcf=install/ex_2_1_jacobianos/share/ex_2_1_jacobianos/models/brazo_3r.xml
```

## Salida esperada
El brazo estira el codo de q3 = 1.2 a 0 rad. El elipsoide verde tiene como semiejes los valores singulares de Jp: son las velocidades del efector por 1 rad/s articular. Al estirar el codo se aplana hasta un disco (singularidad) y w = |det Jp| cae a 0, con los mismos valores que imprime la terminal:

![manipulabilidad](img/manipulabilidad.gif)

```
Brazo RRR: h=0.40 m  L2=0.40 m  L3=0.35 m
1000 configuraciones aleatorias:
  MuJoCo vs numérico   traslación=2.22e-10  rotación=3.76e-10
  MuJoCo vs analítico  traslación=4.44e-16  rotación=6.66e-16

q = (0.5, -0.3, 0.8) rad
Jp (traslación) =
   [ -0.33046  -0.04352  -0.14726]
   [ +0.60491  -0.02378  -0.08045]
   [ +0.00000  -0.68929  -0.30715]
Jr (rotación) =
   [ +0.00000  -0.47943  -0.47943]
   [ +0.00000  +0.87758  +0.87758]
   [ +1.00000  +0.00000  +0.00000]

Manipulabilidad al estirar el codo (q = (0, 0.3, q3)):
  q3=1.20  w=0.05309
  q3=0.60  w=0.04741
  q3=0.20  w=0.01917
  q3=0.05  w=0.00497
  q3=0.00  w=0.00000
```
- **Numérico:** el error de 10⁻¹⁰ es el propio de las diferencias finitas con ε = 10⁻⁶.
- **Analítico:** coincide al nivel del redondeo de `double`.
- **Rotación:** las columnas 2 y 3 de Jr son iguales porque hombro y codo giran alrededor del mismo eje.

## Estructura del ejemplo
```
ex_2_1_jacobianos/
├── img/manipulabilidad.gif    # imagen de «Salida esperada»
├── CMakeLists.txt  package.xml
├── models/brazo_3r.xml                    # brazo RRR (también lo usa el 2.2)
├── include/ex_2_1_jacobianos/jacobianos.hpp
├── src/
│   ├── jacobianos.cpp                     # MuJoCo, numérico, analítico, manipulabilidad
│   └── comparar_jacobianos.cpp            # ejecutable
├── launch/comparar_jacobianos.launch.py
└── test/
    ├── test_unit_jacobianos.cpp
    └── test_comparar_jacobianos.launch.py
```

## Recorrido por los componentes

### `models/brazo_3r.xml`
| Elemento | Significado |
|---|---|
| `hombro_giro` (`axis="0 0 1"`) en `base`, a z = 0.1 | q1: giro de la base |
| `hombro` (`axis="0 1 0"`) en `brazo`, a z = 0.1 + 0.3 = **h** = 0.4 | q2: cabeceo del brazo |
| `codo` (`axis="0 1 0"`) en `antebrazo`, a x = **L2** = 0.4 | q3: cabeceo del antebrazo |
| `site "efector"` a x = **L3** = 0.35 | Punta del brazo |
| `<default><joint damping armature/>` | Para cuando se simule con física (sección 3) |

### `include/.../jacobianos.hpp` y `src/jacobianos.cpp`
| Función | Qué hace | Cómo |
|---|---|---|
| `leer_geometria(m)` | h, L2 y L3 **del modelo** | `body_pos` de `base`, `brazo` y `antebrazo`, y `site_pos` del efector |
| `posicion_efector(m, d, q)` | Cinemática directa | `qpos = q`, `mj_kinematics` y `site_xpos` |
| `jacobiano_mujoco(m, d, q)` | Jacobiano de MuJoCo | `mj_kinematics` + `mj_comPos` y `mj_jacSite(m, d, jacp, jacr, site)`. Devuelve matrices 3×nv por filas, en el marco del **mundo** |
| `jacobiano_numerico(m, d, q, ε)` | Diferencias centradas | Columna k de Jp = (p(q+εeₖ) − p(q−εeₖ))/2ε. Para la rotación, Ṙ ≈ (R₊ − R₋)/2ε y [ω]× = Ṙ·Rᵀ, de donde se extraen ωx = w₂₁, ωy = w₀₂ y ωz = w₁₀ |
| `jacobiano_analitico(g, q)` | Derivada a mano | Con r = L2 cos q2 + L3 cos(q2+q3): x = r cos q1, y = r sin q1, z = h − L2 sin q2 − L3 sin(q2+q3). Columnas de Jr: eje Z, y dos veces el eje Y girado (−sin q1, cos q1, 0) |
| `diferencia_maxima(a, b)` | Peor diferencia elemento a elemento | |
| `manipulabilidad(jp)` | w = \|det Jp\| | Para Jp cuadrada, √det(J·Jᵀ) = \|det J\| |

### `src/comparar_jacobianos.cpp`
Genera configuraciones aleatorias dentro de `jnt_range` con semilla fija (42), compara los tres jacobianos, imprime uno de ejemplo y recorre q3 → 0 mostrando cómo cae la manipulabilidad.

### `CMakeLists.txt` y `package.xml`
Siguen la plantilla del 0.4 y reutilizan `ex_0_4_hola_mujoco::ex_0_4_hola_mujoco_lib`.

## Cómo funciona por dentro: el jacobiano en MuJoCo
```mermaid
flowchart TD
    Q["qpos"] --> K["mj_kinematics<br>xanchor, xaxis (ejes de las joints en el mundo), site_xpos"]
    K --> C["mj_comPos<br>centros de masas (mj_jacBodyCom y dinámica)"]
    C --> JS["mj_jacSite: para cada GDL i que mueve el site"]
    JS --> T{"tipo de joint"}
    T -->|"bisagra"| H["Jp[:, i] = eje_i × (p_site − anclaje_i)<br>Jr[:, i] = eje_i"]
    T -->|"corredera"| S["Jp[:, i] = eje_i<br>Jr[:, i] = 0"]
```
Por eso el resultado es exacto, no aproximado, y coincide con el analítico. Hay variantes para cuerpos (`mj_jacBody`), centros de masas (`mj_jacBodyCom`) y puntos arbitrarios (`mj_jac`).

**Singularidad.** Con el codo estirado, las columnas 2 y 3 de Jp son paralelas: el efector no puede moverse en la dirección del brazo. w → 0 y la inversa de J explota. El ejemplo 2.2 muestra cómo lo resuelve el amortiguamiento (DLS).

## Tests
```bash
colcon test --base-paths src/mujoco_tutorial --packages-select ex_2_1_jacobianos
colcon test-result --test-result-base build/ex_2_1_jacobianos --verbose
```
| Test | Qué verifica |
|---|---|
| `test_unit_jacobianos` | h = 0.4, L2 = 0.4 y L3 = 0.35 leídas del modelo. Brazo estirado en (0.75, 0, 0.4). En 200 configuraciones: MuJoCo vs numérico < 1e-6 y vs analítico < 1e-12. **J·q̇ = velocidad del site** dada por `mj_objectVelocity` (< 1e-12). w > 0.01 con el codo doblado y < 1e-12 estirado |
| `test_comparar_jacobianos.launch.py` | El binario termina con 0 y sus errores impresos cumplen las mismas cotas; w(q3 = 0) < 1e-4 |

## Problemas frecuentes
| Síntoma | Causa y solución |
|---|---|
| `mj_jacSite` devuelve ceros o valores viejos | Falta `mj_kinematics` (y `mj_comPos`) tras cambiar `qpos`. `mj_forward` también vale |
| Rotación con signos cambiados frente a mi cálculo | MuJoCo da ω en el marco del mundo. Para el marco local, multiplica por Rᵀ |
| `mj_objectVelocity` no coincide | Su resultado es **[ω; v]** (rotación primero); `flg_local=0` para el marco del mundo |

## Para saber más
- [MuJoCo: `mj_jac*`](https://mujoco.readthedocs.io/en/stable/APIreference/APIfunctions.html#mj-jac) y [`mj_objectVelocity`](https://mujoco.readthedocs.io/en/stable/APIreference/APIfunctions.html#mj-objectvelocity).
- Siciliano et al., *Robotics: Modelling, Planning and Control*, cap. 3 (jacobiano geométrico).
- T. Yoshikawa, *Manipulability of robotic mechanisms*, IJRR 1985.
