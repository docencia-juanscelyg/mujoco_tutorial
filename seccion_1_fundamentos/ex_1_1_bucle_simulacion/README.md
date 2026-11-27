[← Volver a la Sección 1 – Fundamentos de MuJoCo](../README.md)

# Ejemplo 1.1 – Bucle de simulación: el periodo del péndulo

> **Tipo de ejemplo:** doble.
> - `python/`: Python **sin ROS**. Solo necesita el venv; ni colcon ni `source` de ROS.
> - `cpp/`: paquete colcon `ament_cmake` (C++).
>
> Las dos partes hacen lo mismo con la misma API y comparten el modelo de `models/`.

Todo programa de MuJoCo tiene la misma estructura: cargar un modelo, crear su estado y llamar a `mj_step` en un bucle. Aquí ese bucle se usa para algo medible: el **periodo de un péndulo**. Se compara con la teoría de ángulos pequeños, que se equivoca a gran amplitud, y con la teoría exacta, que MuJoCo reproduce con un error de 10⁻¹¹. El ejemplo también muestra cómo ejecutar el bucle **en tiempo real** con un visor, en Python y en C++.

## Qué aprenderás
- El bucle básico: `MjModel` → `MjData` → `mj_step`, en Python y en C++.
- A leer magnitudes físicas del modelo: masa, centro de masas e inercia articular con `mj_fullM`.
- A medir una magnitud en la simulación (cruces por cero interpolados) y validarla contra la teoría.
- La diferencia entre simular **lo más rápido posible** y simular **en tiempo real** para verlo.
- El visor pasivo de Python (`mujoco.viewer.launch_passive`) y un visor C++ con GLFW (`mjv_*` / `mjr_*`).

## Requisitos previos
- Sección 0 completo: venv, `mujoco_vendor` y el [ejemplo 0.4](../../seccion_0_instalacion/ex_0_4_hola_mujoco/), cuya librería reutiliza la parte C++.
- Para el visor C++: `libglfw3-dev`, que se instala con `rosdep install`. Sin él se compila todo menos `visor_pendulo`.

## Ejecutarlo

**Python** (solo el venv):
```bash
source ~/mujoco_tutorial/.venv/bin/activate
cd ~/mujoco_tutorial/src/mujoco_tutorial/seccion_1_fundamentos/ex_1_1_bucle_simulacion/python
python pendulo.py                          # tabla: medido vs teoría
python pendulo.py --theta0 45 120          # otras amplitudes (grados)
python visor_pendulo.py --theta0 120       # visor en tiempo real
```

**C++:**
```bash
cd ~/mujoco_tutorial
source /opt/ros/rolling/setup.bash && source .venv/bin/activate
colcon build --base-paths src/mujoco_tutorial --packages-up-to ex_1_1_bucle_simulacion
source install/setup.bash
ros2 run ex_1_1_bucle_simulacion periodo_pendulo
ros2 run ex_1_1_bucle_simulacion visor_pendulo 120
```

## Salida esperada
Visor en tiempo real: `python visor_pendulo.py` o `ros2 run ex_1_1_bucle_simulacion visor_pendulo`. Las dos versiones muestran el péndulo soltado a 60° y el texto con t y θ:

![visor_pendulo](img/visor_pendulo.gif)


Las dos versiones imprimen la misma tabla:
```
Modelo: I=1.0010 kg·m²  m=1.000 kg  d=1.000 m  g=9.81 m/s²  dt=0.001 s
 θ₀ (°)  medido (s)  exacto (s)  err. exacto   T₀ (s)   err. T₀
    5.0     2.00803     2.00803     1.54e-11  2.00707     0.05%
   30.0     2.04201     2.04201     7.15e-11  2.00707     1.74%
   90.0     2.36903     2.36903     1.37e-10  2.00707    18.03%
  150.0     3.53687     3.53687     1.45e-09  2.00707    76.22%
```
- **err. exacto** ≈ 10⁻¹⁰: el integrador RK4 con `dt` = 1 ms reproduce la física casi sin error.
- **err. T₀** crece con la amplitud: la fórmula de ángulos pequeños da un periodo un 18 % corto a 90°.

`python visor_pendulo.py --sin-visor --segundos 2` ejecuta el bucle de tiempo real sin ventana:
```
simulado=2.000 s  reloj=2.000 s  factor=1.000
```

## Estructura del ejemplo
```
ex_1_1_bucle_simulacion/
├── img/visor_pendulo.gif           # salida esperada (README)
├── models/pendulo.xml              # péndulo de 1 m y 1 kg (compartido)
├── python/                         # Python sin ROS (COLCON_IGNORE)
│   ├── pendulo.py                  # teoría + simulación + medida del periodo
│   ├── visor_pendulo.py            # bucle en tiempo real con visor pasivo
│   ├── pytest.ini  COLCON_IGNORE
│   └── test/
│       ├── test_unit_pendulo.py    # teoría, cruces y periodo
│       └── test_scripts.py         # ejecuta los dos scripts
└── cpp/                            # paquete colcon ex_1_1_bucle_simulacion
    ├── CMakeLists.txt  package.xml
    ├── include/ex_1_1_bucle_simulacion/pendulo.hpp
    ├── src/
    │   ├── pendulo.cpp             # gemelo de python/pendulo.py
    │   ├── periodo_pendulo.cpp     # ejecutable: la tabla
    │   └── visor_pendulo.cpp       # ejecutable: visor GLFW en tiempo real
    ├── launch/periodo_pendulo.launch.py
    └── test/
        ├── test_unit_pendulo.cpp
        └── test_periodo_pendulo.launch.py
```

## Recorrido por los componentes

### `models/pendulo.xml`
| Elemento | Significado |
|---|---|
| `<option timestep="0.001" integrator="RK4">` | Paso de 1 ms con Runge-Kutta 4. Sin contactos, RK4 conserva la energía casi perfectamente |
| `<visual><global azimuth elevation>` | Ángulo inicial de la cámara del visor |
| `<geom name="soporte">` dentro de `<worldbody>` | Las geometrías del cuerpo «mundo» son fijas |
| `<joint type="hinge" axis="0 1 0" damping="0">` | Bisagra sin rozamiento en el eje Y |
| `<geom type="capsule" ... mass="0">` | Varilla sin masa |
| `<geom type="sphere" pos="0 0 -1" size="0.05" mass="1">` | Esfera de 1 kg y 5 cm de radio en el extremo. Al tener tamaño, su inercia propia (2/5·m·r²) se suma a la de la masa puntual: I = 1.001 kg·m² |

### `python/pendulo.py`
| Función | Qué hace | Cómo |
|---|---|---|
| `cargar_modelo(ruta)` | Compila el MJCF | `mujoco.MjModel.from_xml_path` |
| `parametros_fisicos(modelo)` | Devuelve I, m, d y g **leídos de MuJoCo** | `mj_forward` calcula M(q). `mj_fullM(modelo, datos, M)` la pasa a matriz densa (en 3.12 la dispersa está en `datos.M`). Masa y centro de masas salen de `body_mass` y `body_ipos`, localizando el cuerpo con `mj_name2id(..., mjOBJ_BODY, "pendulo")`. La gravedad sale de `opt.gravity` |
| `periodo_angulos_pequenos(modelo)` | T₀ = 2π·√(I/(m·g·d)) | Linealiza sin θ ≈ θ |
| `integral_eliptica_k(k)` | K(k) | Media aritmético-geométrica: K = π / (2·AGM(1, √(1−k²))). Sin SciPy |
| `periodo_exacto(modelo, θ₀)` | T = T₀·2K(sin(θ₀/2))/π | Solución exacta del péndulo no lineal |
| `simular(modelo, θ₀, duracion)` | Trayectoria θ(t) | `datos.qpos[0] = θ₀`, `qvel = 0` y un `mj_step` por paso; guarda `datos.time` y `qpos[0]` |
| `cruces_ascendentes(t, x)` | Instantes en que x pasa de − a + | Interpola linealmente entre las dos muestras: precisión muy inferior a `dt` |
| `periodo_medido(t, θ)` | Media del tiempo entre cruces consecutivos | Lanza `ValueError` con menos de dos cruces |
| `main()` | Imprime la tabla | Opciones `--theta0` (grados) y `--duracion` |

### `python/visor_pendulo.py`
| Elemento | Descripción |
|---|---|
| `RelojTiempoReal` | `esperar(t_sim)` duerme hasta que el reloj de pared alcanza `t_sim`. Si la simulación va retrasada, no duerme |
| `bucle_sin_visor(...)` | Simula en bloques de ~1/60 s (17 pasos) y duerme entre bloques. Cuenta **pasos enteros**: comparar `datos.time < 2.0` puede no terminar nunca por redondeo |
| `bucle_con_visor(...)` | `with mujoco.viewer.launch_passive(modelo, datos) as visor:` y, mientras `visor.is_running()`, ejecuta 17 × `mj_step`, `visor.sync()` y espera |
| `main()` | `--theta0`, `--sin-visor`, `--segundos` |

**Visor pasivo y visor gestionado:**
- `launch_passive` dibuja en otro hilo y **tú** controlas el bucle. Es lo que se necesita para meter un controlador.
- `mujoco.viewer.launch(modelo)` hace todo el bucle por ti (es lo que usa el ejemplo 0.3).

`visor.sync()` es el único momento en que el visor lee `datos`. Por eso nunca ve un estado a medio calcular.

### `cpp/include/.../pendulo.hpp` y `cpp/src/pendulo.cpp`
Tienen las mismas funciones y nombres que `pendulo.py` (`parametros_fisicos`, `periodo_exacto`, `simular`, `cruces_ascendentes`, `periodo_medido`...), con estas diferencias propias de C++:
- `ruta_modelo()` usa `ament_index_cpp::get_package_share_path("ex_1_1_bucle_simulacion")`.
- `mj_fullM(m, d, matriz.data())` escribe en un `std::vector<mjtNum>` de nv×nv.
- `mju_norm3` es la norma de un vector de 3 componentes, de la librería matemática de MuJoCo.
- `Parametros` y `Trayectoria` son `struct` sencillos.
- Reutiliza `hola_mujoco::ModelPtr`, `DataPtr` y `cargar_modelo` del ejemplo 0.4.

### `cpp/src/periodo_pendulo.cpp`
Imprime la misma tabla que la versión Python. Las amplitudes se pueden pasar como argumentos, en grados.

### `cpp/src/visor_pendulo.cpp`
Está adaptado de `sample/basic.cc` de MuJoCo (Apache 2.0), que el vendor instala en `/opt/ros/rolling/opt/mujoco_vendor/sample/`.

| Pieza | Función |
|---|---|
| `mjvCamera`, `mjvOption` | Cámara abstracta y qué se dibuja |
| `mjvScene` + `mjv_makeScene(m, &scn, 2000)` | Lista de hasta 2000 geometrías |
| `mjrContext` + `mjr_makeContext(m, &con, mjFONTSCALE_150)` | Recursos de OpenGL: necesita la ventana GLFW ya creada y su contexto activo |
| Callbacks GLFW (`teclado`, `boton_raton`, `mover_raton`, `rueda`) | Traducen el ratón a `mjv_moveCamera`. Retroceso reinicia |
| Bucle | Avanza `mj_step` hasta que el tiempo simulado alcanza al de reloj (`std::chrono::steady_clock`), luego `mjv_updateScene` → `mjr_render` → `mjr_overlay` (texto) → `glfwSwapBuffers` |

### `cpp/CMakeLists.txt` y `cpp/package.xml`
Novedades respecto a la plantilla del 0.4:

| Elemento | Por qué |
|---|---|
| `find_package(ex_0_4_hola_mujoco)` + `ex_0_4_hola_mujoco::ex_0_4_hola_mujoco_lib` | Reutiliza una librería de **otro paquete**, gracias al `ament_export_targets` del 0.4 |
| `find_package(glfw3 QUIET)` + `if(glfw3_FOUND)` | El visor es opcional: sin GLFW se compila todo lo demás y se avisa |
| `target_link_libraries(visor_pendulo ... glfw)` | `glfw` es el target que define `glfw3Config.cmake` |
| `install(FILES ${CMAKE_CURRENT_SOURCE_DIR}/../models/pendulo.xml ...)` | El modelo está **fuera** del paquete, compartido con Python, y se instala en `share/` |
| `<depend>libglfw3-dev</depend>` | Clave de rosdep: `rosdep install` instala GLFW |

## Cómo funciona por dentro: rápido o en tiempo real
```mermaid
flowchart LR
    subgraph RAP["Lo más rápido posible"]
        direction TB
        R1["for i in range(N)"] --> R2["mj_step(m, d)"]
        R2 --> R1
        R2 --> R3["20 s simulados<br>en ~0.1 s de reloj"]
    end
    subgraph TR["Tiempo real (visor)"]
        direction TB
        T1["cada fotograma (~1/60 s)"] --> T2["17 × mj_step(m, d)<br>+17 ms simulados"]
        T2 --> T3["visor.sync(): dibuja"]
        T3 --> T4["dormir hasta<br>reloj ≈ datos.time"]
        T4 --> T1
    end
```
`mj_step` no sabe nada del reloj: avanza `timestep` segundos simulados por llamada. Para medir algo (este ejemplo, los tests) conviene simular lo más rápido posible. Para verlo hay que frenar el bucle. Lo mismo ocurrirá en la sección 3 con `/clock`: el tiempo de simulación y el de pared son cosas distintas.

## Tests
```bash
# Python
cd python && python -m pytest
# C++
colcon test --base-paths src/mujoco_tutorial --packages-select ex_1_1_bucle_simulacion
colcon test-result --test-result-base build/ex_1_1_bucle_simulacion --verbose
```
| Test | Qué verifica |
|---|---|
| `test_unit_pendulo.py` / `test_unit_pendulo.cpp` | I = 1.001 kg·m² (= m·L² + 2/5·m·r²), m = 1, d = 1, g = 9.81; K(0) = π/2 y K(sin 45°) = 1.854075; cruces de una senoide en 0.1 y 1.1 s (±1e-6); **periodo medido vs exacto con error relativo < 1e-6** a 5°, 30°, 90° y 150°; a 90°, T/T₀ > 1.15 |
| `test_scripts.py` | `pendulo.py` imprime la tabla con error < 1e-6; el bucle de tiempo real sin visor da un factor reloj/simulación entre 0.9 y 1.05 |
| `test_periodo_pendulo.launch.py` | `periodo_pendulo` termina con 0 y sus cuatro filas tienen error < 1e-6 |

Los visores no tienen test automático porque necesitan pantalla.

## Problemas frecuentes
| Síntoma | Causa y solución |
|---|---|
| `AttributeError: 'MjData' object has no attribute 'qM'` | En MuJoCo 3.12 la matriz de masas dispersa se llama `d.M`. Usa `mj_fullM(m, d, matriz)` para la versión densa ([FAQ](../../docs/FAQ.md)) |
| Avisos `Wayland: The platform does not provide the window position`, `libdecor-gtk`, `OpenGL error 0x502` al abrir el visor | Son inofensivos ([FAQ](../../docs/FAQ.md)) |
| `GLFW no encontrado: no se compila visor_pendulo` | `sudo apt install libglfw3-dev` o `rosdep install --from-paths src --ignore-src` |
| El bucle de tiempo real no termina | Comparar tiempos flotantes (`while d.time < T`). Cuenta pasos enteros |

## Para saber más
- [MuJoCo: simulación](https://mujoco.readthedocs.io/en/stable/programming/simulation.html): `mj_step`, `mj_forward`.
- [MuJoCo: visualización](https://mujoco.readthedocs.io/en/stable/programming/visualization.html) y [visor Python](https://mujoco.readthedocs.io/en/stable/python.html#interactive-viewer).
- Péndulo no lineal e integral elíptica: cualquier texto de mecánica clásica (p. ej. Goldstein, cap. 3).
