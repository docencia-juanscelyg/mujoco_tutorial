[← Volver al índice del tutorial](../README.md)

# FAQ – Problemas de instalación y compilación

Cada entrada: **síntoma → causa → solución**. Añadir una entrada por cada problema nuevo que aparezca.

---

### 1. "Jazzy no aparece en apt en Ubuntu 26.04"
- **Causa**: ROS 2 Jazzy solo se publica para Ubuntu 24.04 (noble).
- **Solución**: el tutorial usa **ROS 2 Rolling** en Ubuntu 26.04. Ver [instalacion.md](instalacion.md).

### 2. `ros-rolling-mujoco-*` no se encuentra con apt
- **Causa**: a fecha de 2026-11-26, en resolute estos paquetes están en el repositorio `ros2-testing`.
- **Solución**: comprobar que `/etc/apt/sources.list.d/ros2.sources` apunta a `http://packages.ros.org/ros2-testing/ubuntu`, y ejecutar `apt-cache policy ros-rolling-mujoco-vendor`.

### 3. Hay dos MuJoCo C en el sistema (`libmujoco-dev` de Ubuntu y `mujoco_vendor`)
- **Síntoma**: Ubuntu 26.04 ofrece `libmujoco-dev` (3.5.0), que puede estar instalado, mientras que `mujoco_vendor` trae la 4.2.0 (la versión de `versions.yaml`). Puede aparecer un `find_package(mujoco)` que encuentra la versión equivocada, o el error `mjVERSION_HEADER != mj_version()` en tiempo de ejecución.
- **Causa**: dos instalaciones de la librería con versiones distintas.
- **Solución**: en CMake usar siempre `find_package(mujoco_vendor REQUIRED)` y enlazar `mujoco::mujoco` (ver la plantilla del ejemplo 0.4). Para comprobar qué librería se carga: `ldd <ejecutable> | grep mujoco`. Debe aparecer `/opt/ros/rolling/opt/mujoco_vendor/lib`. Si da problemas, desinstalar `libmujoco-dev` (requiere sudo).

### 4. `python3 -m pip`: "No module named pip"
- **Causa**: Ubuntu no instala pip en el Python del sistema (además, PEP 668 impide usarlo fuera de un venv).
- **Solución**: no usar pip del sistema. Crear el venv del tutorial (`python3 -m venv --system-site-packages ...`, paquete `python3-venv`); dentro del venv sí hay pip.

### 5. ¿Cómo sé qué versión de MuJoCo trae `mujoco_vendor`?
```bash
grep mjVERSION_HEADER /opt/ros/rolling/opt/mujoco_vendor/include/mujoco/mujoco.h
# 4002000 -> 4.2.0
python -c "import mujoco; print(mujoco.__version__)"   # dentro del venv, debe dar lo mismo
```

### 6. `ModuleNotFoundError: No module named 'mujoco'` al hacer `ros2 run` de un paquete Python
- Solo afecta a los paquetes colcon Python **con ROS**. Los ejemplos sin ROS se ejecutan con `python script.py` dentro del venv.
- **Causa**: el paquete se compiló sin el venv activado: `colcon` resolvió a `/usr/bin/colcon`, que usa el intérprete del sistema. Los ejecutables quedan con *shebang* `#!/usr/bin/python3`, que no ve el venv.
- **Solución**: activar el venv antes de compilar; `which colcon` debe dar `.../.venv/bin/colcon` (lanzador que crea `crear_venv.sh`). Si no existe, vuelve a ejecutar `crear_venv.sh`. Comprobar con `head -1 install/<pkg>/lib/<pkg>/<ejecutable>` → debe ser `.../.venv/bin/python`.

### 7. `ament_index_cpp/get_package_share_directory.hpp: No such file`
- **Causa**: en Rolling la API C++ de `ament_index_cpp` es `get_package_share_path()` (cabecera `get_package_share_path.hpp`), que devuelve `std::filesystem::path`. La antigua `get_package_share_directory()` ya no está.
- **Solución**: ver `ex_0_4_hola_mujoco/src/simulacion.cpp`.

### 8. Warning `format '%d' expects 'int' ... mjtSize` al imprimir `m->nq`
- **Causa**: desde MuJoCo 3.12 los tamaños del modelo (`nq`, `nv`, `nu`...) son `mjtSize` (entero de 64 bits).
- **Solución**: `static_cast<long long>(m->nq)` con `%lld`, o usar `std::cout`.

### 9. Un `test_xxx.launch.py` de un paquete Python da `collection failure` / `No module named 'test_xxx'`
- **Causa**: el plugin de pytest de `launch_testing` en Rolling **ignora** los ficheros `*.launch.py`, y pytest no puede importar un módulo con un punto en el nombre.
- **Solución**: en paquetes `ament_python` los launch tests se llaman **`test/test_<nombre>_launch.py`** (con guion bajo, p. ej. `test_pid_headless_launch.py`). En `ament_cmake` se pueden llamar `test_<nombre>.launch.py`, porque se registran con `add_launch_test()`.

### 10. Launch test: `Processes under test stopped before tests completed` / `KeyboardInterrupt` al arrancar
- **Causa**: si solo hay tests `post_shutdown`, `launch_testing` apaga los procesos nada más arrancar. Y si el único proceso termina enseguida, el launch acaba antes que los tests activos.
- **Solución**: añadir `launch_testing.util.KeepAliveProc()` al `LaunchDescription` y un test activo que haga `proc_info.assertWaitForShutdown(process=..., timeout=...)` (ver los tests de la sección 0).

### 11. Un test no encuentra un paquete que sí está compilado en el workspace (`ros2 pkg prefix` devuelve el de `/opt/ros`)
- **Causa**: `colcon test` solo carga en el entorno las **dependencias declaradas** del paquete que se prueba, no todo el workspace.
- **Solución**: declarar la dependencia en `package.xml` o, para tests que inspeccionan el workspace (0.5), ejecutar `bash -c "source <ws>/install/setup.bash && ..."`.

### 12. Avisos al lanzar las demos de `mujoco_ros2_control` (no son errores)
- `rmem_max (4194304) is lower than the recommended minimum`: aviso de CycloneDDS. Para quitarlo: `sudo sysctl -w net.core.rmem_max=8388608`. Opcional.
- `Could not enable FIFO RT scheduling policy`: el usuario no tiene permisos de tiempo real. Es irrelevante en simulación.
- `OpenGL error 0x502 in or before mjr_makeContext` en `headless:=true`: el contexto offscreen se crea igualmente y las cámaras publican.
- `Unable to find the actuator 'gripper_right_finger_joint'`: es propio de la demo, que trata ese dedo como articulación pasiva.

### 13. Los tests de ROS se ven entre sí o ven otros robots de la red
- **Causa**: todos usan el mismo `ROS_DOMAIN_ID`.
- **Solución**: cada launch test del tutorial fija su propio `ROS_DOMAIN_ID` (41, 42...) y `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` antes de importar `rclpy`. No ejecutes dos `colcon test` del mismo paquete a la vez.

### 14. `UnboundLocalError: cannot access local variable 'mujoco'`
- **Causa**: un `import mujoco.viewer` **dentro de una función** convierte `mujoco` en variable local de esa función, también en las líneas anteriores.
- **Solución**: `import mujoco.viewer as visor` (o importarlo arriba del módulo).

### 15. ¿Dónde se descargan los robots de Menagerie?
- `mujoco_menagerie` (pip) los descarga la primera vez a `~/.cache/mujoco_menagerie/` (el Panda ocupa unos 34 MB). Sin red, solo funcionan los robots que ya estén en caché.

### 16. Tests "solo local" (render) en una máquina sin GPU
- Los tests marcados `@pytest.mark.solo_local` necesitan EGL. Para omitirlos: `TUTORIAL_SOLO_HEADLESS=1 colcon test ...`.

### 17. `colcon test` de mujoco_ros2_control desde fuente: ¿cuánto tarda y qué es normal?
- Unos 2 min en un portátil reciente. Con 0.1.5 el resultado es `mujoco_ros2_control` 235 tests, `plugins` 54, `tests` 101 (13 omitidos por el propio proyecto) y 0 fallos.

### 18. ¿Un ejemplo Python necesita `source` de ROS o colcon?
- **No, si no usa ROS.** Los ejemplos Python sin ROS (0.1, 0.3...) tienen `COLCON_IGNORE` y `pytest.ini`: se ejecutan con `python <script>.py` y se prueban con `python -m pytest` desde su carpeta, solo con el venv activado.
- Si un test de esos ejemplos falla con `ModuleNotFoundError: rclpy` o `ament_index_python`, es un error del ejemplo: no deben importarlos.
- Para comprobar que de verdad no dependen de ROS: `env -i HOME=$HOME PATH=/usr/bin:/bin bash -c 'source ~/mujoco_tutorial/.venv/bin/activate && python -m pytest'`.

### 19. `ros2 topic echo --once /topic` termina al instante con "Could not determine the type for the passed topic"
- **Causa**: sin tipo, `ros2 topic echo` pregunta el tipo al *daemon* de `ros2`. Si el topic todavía no existe (la simulación está arrancando), el daemon responde enseguida y `echo` termina en lugar de esperar. La primera vez en un dominio nuevo no pasa, porque arrancar el daemon da tiempo a que aparezca el topic. Por eso parece un fallo intermitente.
- **Solución**: indicar el tipo explícitamente, que hace que `echo` se suscriba y espere: `ros2 topic echo --once /joint_states sensor_msgs/msg/JointState`. En código, suscribirse con `rclpy`.

### 20. EGL falla con "Authorization required, but no authorization protocol specified"
- **Síntoma**: `eglInitialize` falla (o se imprime ese mensaje varias veces) en un entorno con `DISPLAY` pero sin `XAUTHORITY`, p. ej. dentro de `env -i`, por SSH o en un servicio. Sin embargo, el render de MuJoCo con `MUJOCO_GL=egl` funciona.
- **Causa**: `eglGetDisplay(EGL_DEFAULT_DISPLAY)` intenta conectarse al servidor X de `DISPLAY`, y sin la cookie de `XAUTHORITY` no tiene permiso. MuJoCo no usa esa vía: abre EGL directamente sobre la GPU con `eglQueryDevicesEXT` + `eglGetPlatformDisplayEXT(EGL_PLATFORM_DEVICE_EXT, …)`.
- **Solución**: para render sin ventana, usar la *platform device*, como hacen MuJoCo y `comprobar_egl()` del ejemplo 0.1. Si de verdad necesitas el servidor X, pasa también `XAUTHORITY` al entorno.

### 21. `AttributeError: 'MjData' object has no attribute 'qM'` (o `d->qM` no compila)
- **Causa**: desde MuJoCo 3.12 la matriz de masas dispersa de `mjData` se llama `M` (antes `qM`), y `mj_fullM` cambió de firma: ahora recibe `mjData`.
- **Solución**: para la matriz densa, `mj_fullM(m, d, dst)` en C (`dst` de nv×nv) o `mujoco.mj_fullM(m, d, M)` en Python, con `M = np.zeros((m.nv, m.nv))`. Ver el ejemplo 1.1.

### 22. Cambio `m.geom_pos` / `m.geom_quat` después de compilar y la geometría no se mueve
- **Causa**: si el marco de una geom coincide con el de su cuerpo al compilar (p. ej. una geom del mundo sin `pos`/`quat`, o centrada en su cuerpo), MuJoCo lo marca en `m.geom_sameframe` y usa directamente la pose del cuerpo: después ignora `geom_pos`/`geom_quat`.
- **Solución**: modificar el modelo **antes** de compilar con `MjSpec` (`spec.geom("nombre").quat = ...; spec.compile()`), como en el ejemplo 1.4. Los parámetros numéricos (fricción, opciones, ganancias, `dof_damping`...) sí se pueden cambiar en el `MjModel` compilado.

### 23. Avisos al abrir un visor en Wayland: `libdecor-gtk`, `The platform does not provide the window position`, `OpenGL error 0x502 in or before mjr_makeContext`
- Son inofensivos: el visor funciona. Los dos primeros vienen de GLFW en Wayland (sin decoraciones de ventana del sistema); el tercero, de la creación del contexto de MuJoCo.

### 24. Pongo `noise="..."` en un sensor del MJCF y `sensordata` sigue saliendo exacto
- **Causa**: MuJoCo **no aplica** el ruido de los sensores; solo guarda el valor en `m->sensor_noise`.
- **Solución**: añadirlo en el propio código leyendo `sensor_noise` (ver `ModeloSensores::con_ruido` en el ejemplo 1.3).

### 25. `WARNING: Nan, Inf or huge value in QACC at DOF n. The simulation is unstable`
- **Causa**: la integración ha divergido. MuJoCo lo cuenta en `d.warning[mjWARN_BADQACC]` y reinicia el estado (`qpos` vuelve al inicial). Típico con amortiguamientos o servos de velocidad rígidos frente a inercias pequeñas y un `dt` grande.
- **Solución**: `integrator="implicitfast"` (trata implícitamente el `kv` de los actuadores) o un `timestep` menor. RK4 es explícito y diverge antes con fuerzas de amortiguamiento rígidas. Ver el ejemplo 1.4.

### 26. Lo que publico (pose de un site, sensores, `qfrc_actuator`) va un paso por detrás de `qpos`
- **Causa**: `mj_step` calcula las magnitudes derivadas (`xpos`, `site_xpos`, `sensordata`, `qfrc_actuator`...) con el estado de **antes** de integrar y luego avanza `qpos`/`qvel`. Tras `mj_step`, ambos grupos corresponden a instantes distintos (1 paso de diferencia).
- **Solución**: si se publica el estado tras cada paso, llamar a `mj_forward` después de `mj_step` (ejemplos 3.1 y 3.4), o usar `mj_step1`/`mj_step2`. Tras `MjSpec.recompile` también hace falta `mj_forward`.

### 27. RViz va a saltos o se queda atrás respecto a `/joint_states`
- **Causa**: `robot_state_publisher` limita la publicación de `/tf` con el parámetro `publish_frequency`, **20 Hz** por defecto; tf2 interpola entre muestras separadas 50 ms.
- **Solución**: `publish_frequency` por encima de la frecuencia de `/joint_states` (p. ej. 500.0), ver el ejemplo 3.2.

### 28. `recompile with -fPIC` al enlazar un paquete que reutiliza una librería estática de otro
- **Causa**: la librería estática se compiló sin código independiente de posición y acaba dentro de una librería compartida.
- **Solución**: `set_target_properties(<lib> PROPERTIES POSITION_INDEPENDENT_CODE ON)` en el paquete que la exporta (ejemplo 0.4).

### 29. `TransformListener`: `no member named get_node_base_interface` / `rclcpp::spin_some` obsoleto (Rolling)
- En Rolling, `tf2_ros::TransformListener(buffer, *nodo)` recibe el nodo por **referencia**, y `rclcpp::spin_some(nodo)` está obsoleto: usar `rclcpp::executors::SingleThreadedExecutor` (ejemplo 3.2).

### 30. Un nodo que combina dos topics (RGB y profundidad) nunca encuentra la pareja
- **Causa**: los mensajes de topics distintos llegan en cualquier orden; comparar con «el último» del otro topic falla si llega antes.
- **Solución**: guardarlos por sello de tiempo y procesar cuando estén ambos (ejemplo 3.3), o `message_filters.TimeSynchronizer`.

### 31. Capturar RViz para documentación en GNOME/Wayland
- `wf-recorder` no funciona en GNOME (solo compositores wlroots). Lanzar RViz con `QT_QPA_PLATFORM=xcb` (XWayland) y capturar su ventana con `import -window <id>` (`xwininfo -root -tree` da el id). Lo automatiza `tools/capturar_ros.py`. El visor de `mujoco_ros2_control` (Simulate, GLFW) usa Wayland y no se puede capturar así: la herramienta graba `/joint_states` de una ejecución real sin ventana y lo reproduce en el mismo MJCF con el render offscreen.

### 32. El conversor URDF→MJCF de `mujoco_ros2_control` falla con `No module named 'trimesh'` o `No such file or directory: 'obj2mjcf'`
- **Causa**: `make_mjcf_from_robot_description.py` importa `trimesh` y llama al ejecutable `obj2mjcf` aunque el robot no tenga mallas. Su `requirements.txt` fija `mujoco==3.8`, que rompería la versión congelada.
- **Solución**: instalar solo esos dos en el venv con las versiones de `versions.yaml` (`pip install trimesh==4.11.4 obj2mjcf==0.0.25`), no el `requirements.txt` completo. Ver el ejemplo 4.1.

### 33. Un servo `<position>` de MuJoCo no llega al objetivo bajo ros2_control
- **Causa**: sin compensación de gravedad, el error estacionario es ≈ par de gravedad / kp.
- **Solución**: kp más alto (ejemplo 4.1), compensar la gravedad en el controlador (sección 2.3) o controlar en esfuerzo (ejemplo 4.3).

### 34. Un robot de ruedas avanza menos de lo que giran sus ruedas (TurtleBot3 de Menagerie)
- **Causa**: en un contacto, MuJoCo usa el **máximo** de `condim` y de `friction` de las dos geoms. Una rueda loca con `friction="0.0001"` y `condim="1"` acaba con μ = 1 contra el suelo y frena el robot. En el TB3 Burger, además, la malla de colisión del chasis llega al suelo. Con las dos cosas, el robot avanza al ~78 % de ω·r.
- **Solución**: `priority="1"` en la geom de la rueda loca, para que mande la suya, y una colisión primitiva del chasis separada del suelo (ejemplo 5.3, `adaptar_tb3`).

### 35. Un nodo no recibe un topic que `ros2 topic echo` sí muestra (EasyNav no ve el láser)
- **Causa**: QoS incompatible. Un publicador `BEST_EFFORT` (p. ej. `qos_profile_sensor_data`) no conecta con un suscriptor `RELIABLE`. El `sensors_node` de EasyNav se suscribe en `RELIABLE`. El aviso es `offering incompatible QoS ... RELIABILITY_QOS_POLICY`.
- **Solución**: publicar en `RELIABLE` (perfil por defecto) o igualar las políticas. Comprobar con `ros2 topic info -v <topic>`.

### 36. El AMCL de EasyNav se queda desplazado unos centímetros con el robot parado
- **Causa**: el `AMCLLocalizer` de `easynav_costmap_localizer` puntúa cada partícula por la fracción de puntos del láser que caen en celdas `LETHAL`. Si el mapa marca solo las celdas cuyo **centro** está dentro de un obstáculo, los impactos en la superficie caen la mitad de las veces en una celda libre. El filtro prefiere entonces desplazar el robot para "meter" los puntos en las paredes macizas (~0.1 m de sesgo).
- **Solución**: en un mapa generado desde la simulación, marcar ocupada toda celda que el obstáculo toque (dilatar media celda) y no rellenar zonas inalcanzables (ejemplo 5.3, `rasterizar`).

### 37. `MjSpec`: `unknown element '...' in equality constraint` tras renombrar una joint
- **Causa**: actuadores (`target`), igualdades (`name1`, `name2`), sensores, etc. referencian las joints **por nombre**. Renombrar la joint no actualiza esas referencias.
- **Solución**: renombrar también las referencias (ejemplo 5.1, `generar_escena_panda.py`).

### 38. MoveIt: `"world" passed to lookupTransform argument source_frame does not exist`
- **Causa**: el SRDF define una virtual joint `world → <base>` y MoveIt planifica en `world`, pero nadie publica ese TF (`computeCartesianPath` transforma los waypoints a ese marco).
- **Solución**: `static_transform_publisher --frame-id world --child-frame-id panda_link0` en el launch (ejemplos 5.1 y 5.2).

### 39. MoveIt Servo: cerca de un obstáculo no obedece ni para alejarse
- **Causa**: `CollisionMonitor` escala **todo** el mando por e^{k(d − umbral)} según la distancia mínima a la escena, sin mirar la dirección del movimiento. Cerca de d = 0 la escala es ~0.001.
- **Solución**: salir con mando articular, pausar Servo y planificar con MoveIt, o reducir `scene_collision_proximity_threshold` (ejemplo 5.2).

### 40. Una velocidad medida sale más baja que la pedida al controlador
- **Causa**: se mide con el reloj de pared y el sistema usa tiempo simulado, que puede ir más lento que el real.
- **Solución**: usar los sellos de los mensajes (TF, cabeceras) para el tiempo, y medir en régimen (ejemplo 5.2).

### 41. MoveIt Servo: `ros2 topic pub` publica twists pero el robot no se mueve
- **Causa**: Servo descarta todo mando cuyo `header.stamp` tenga más de `incoming_command_timeout` de antigüedad. Un mensaje sin sello lleva el instante 0 y siempre es viejo. Con un sello del reloj de pared y Servo en `use_sim_time`, el sello queda en el «futuro» y el último mando no caduca nunca.
- **Solución**: `ros2 topic pub -s ... "{header: {stamp: now, frame_id: panda_link0}, ...}"` (`-s` = tiempo simulado). En los nodos, sellar con `get_clock().now()` y `use_sim_time:=true` (ejemplo 5.2).

### 42. EasyNav no contesta: el cliente se queda en `SENT_GOAL` (ejemplo 5.3)
- **Síntoma**: `navegar_waypoints` envía los waypoints y repite `estado=SENT_GOAL restante=0.00 m` hasta agotar el tiempo; el robot no se mueve.
- **Causa**: el RMW. Sin `RMW_IMPLEMENTATION`, Rolling usa Fast DDS, y con él las respuestas del GoalManager de EasyNav por `/easynav_control` llegan con más de 10 s de retraso o se pierden. El tutorial se ha validado con Cyclone DDS.
- **Solución**: `sudo apt install ros-rolling-rmw-cyclonedds-cpp` y `export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` en `~/.bashrc` ([instalación](instalacion.md), paso 1). `ros2 run tutorial_diag check` lo comprueba (fila «RMW»).

### 43. MoveIt: `move_group` o `servo_node` abortan al arrancar con `Assertion ... & (31)) == 0` de Eigen (ejemplos 5.1 y 5.2)
- **Síntoma**: el proceso muere con código −6 nada más cargar el modelo. La traza pasa por `CollisionEnvFCL::CollisionEnvFCL` y termina en `libfcl.so.0.7.0` con la aserción de alineación de Eigen (`plain_array<double, 16, 0, 32>`).
- **Causa**: un fallo de la `libfcl` de Ubuntu con MoveIt al crear el detector de colisiones FCL, antes de que intervenga el DDS. Aparece en los runners de GitHub Actions (Ubuntu 26.04, x86-64 de AWS) con las mismas versiones de libfcl (0.7.0-3ubuntu1), MoveIt (2.15.3) y Eigen (3.4.0) que el equipo del autor, donde no ocurre. No depende del entorno ni del RMW.
- **Solución**: no la hay desde el tutorial; cambiar a Bullet no sirve porque `PlanningScene` crea antes el detector FCL. El CI compila 5.1 y 5.2 pero no ejecuta sus tests (`--packages-skip`); se validan en local. Si te pasa en tu equipo, avisa con la traza completa.

### 44. `ImportError: ... core bindings ('mujoco-core') are missing` (o `No module named 'mujoco._specs'`) tras cambiar de versión de MuJoCo
- **Síntoma**: tras `pip install mujoco==4.x` en un venv que tenía una 3.x, `import mujoco` falla con ese mensaje.
- **Causa**: desde MuJoCo 4.0 el paquete `mujoco` de pip se reparte en `mujoco-core` y `mujoco-studio`, que escriben en la misma carpeta `site-packages/mujoco/` que el `mujoco` 3.x monolítico. Al actualizar, pip instala los nuevos y después desinstala el viejo, borrando ficheros que ya eran del nuevo.
- **Solución**: volver a ejecutar `crear_venv.sh` (ejemplo 0.3), que desinstala antes el MuJoCo anterior si la versión no coincide. A mano: `pip install --force-reinstall --no-deps mujoco==<v> mujoco-core==<v> mujoco-studio==<v>`.

### 45. Desde MuJoCo 4, un cuerpo que antes se movía libre queda frenado o atascado
- **Síntoma**: el péndulo del ejemplo 1.1 se queda clavado cerca de 90° y su periodo ya no coincide con la teoría; `d.ncon` es mayor que cero desde el instante inicial.
- **Causa**: una geom del cuerpo `world` (el soporte, decorativo) se solapa con la geom de un cuerpo hijo (la varilla nace en el origen). Con MuJoCo 3.12 ese par no generaba contacto; con 4.2.0 sí. El changelog no lo recoge expresamente; se comprobó contando contactos (`d.ncon`, `d.contact`).
- **Solución**: las geoms decorativas llevan `contype="0" conaffinity="0"` (convención del tutorial). Para localizar el par: `mj_forward` y recorrer `d.contact[:d.ncon]` con `mj_id2name` para `geom1` y `geom2`.

### 46. `AttributeError: 'SequentialReader' object has no attribute 'read_next'` (ejemplo 5.4)
- **Causa**: rosbag2 0.36 (Rolling, diciembre de 2026) eliminó `Reader.read_next()`, que estaba obsoleto (ros2/rosbag2#2572).
- **Solución**: `topic, datos, t_recepcion, t_envio = lector.read_next_ext()`. Los dos primeros campos son los de antes; el tercero es el sello de recepción (grabación) y el cuarto el de envío.

