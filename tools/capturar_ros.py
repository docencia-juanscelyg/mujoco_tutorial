"""GIF de ejemplos con ROS (herramienta de mantenimiento).

Dos técnicas:
  - RViz: se graba su ventana (abajo).
  - mujoco_ros2_control: su visor usa Wayland y no se puede capturar con
    `import`; se graba /joint_states de una ejecución REAL sin ventana y se
    reproduce ese estado en el mismo MJCF con el render offscreen de MuJoCo.

Ejecutar con el Python del venv (mujoco) y ROS + workspace cargados.

RViz:
A diferencia de generar_gifs.py (MuJoCo sin pantalla), RViz necesita una
pantalla real. En GNOME/Wayland se lanza RViz por XWayland
(QT_QPA_PLATFORM=xcb) para poder capturar su ventana X11 con `import`
(ImageMagick); `xwininfo` encuentra la ventana por su título.

Requisitos: ROS 2 y el workspace cargados (source install/setup.bash),
sesión gráfica, ImageMagick (import) y x11-utils (xwininfo).

Además genera las imágenes de los ejemplos con ROS cuya salida es texto o datos:
imagen de terminal con la salida real (0.5, 0.6, tutorial_versions) y gráficas
(1.3). La imagen de terminal es la de generar_gifs.py (``imagen_terminal``).

Uso:
    python tools/capturar_ros.py 3.2 4.1
"""
import os
import re
import subprocess
import sys
import tempfile
import time
from pathlib import Path

from PIL import Image

RAIZ = Path(__file__).resolve().parents[1]


def ventana(titulo: str, espera: float = 30.0) -> str:
    """Identificador X11 (0x...) de la ventana cuyo título contiene `titulo`."""
    t0 = time.monotonic()
    while time.monotonic() - t0 < espera:
        arbol = subprocess.run(["xwininfo", "-root", "-tree"], capture_output=True, text=True).stdout
        for linea in arbol.splitlines():
            if titulo in linea and "mutter-x11-frames" in linea:   # marco completo de la ventana
                return re.search(r"0x[0-9a-f]+", linea).group(0)
        time.sleep(0.5)
    raise RuntimeError(f"no aparece la ventana '{titulo}'")


def tapar_titulo(img: Image.Image) -> Image.Image:
    """Tapa el texto de la barra de título de RViz, que lleva la ruta local del .rviz.

    Coordenadas de una captura de la ventana completa a 560 píxeles de ancho.
    """
    img.paste(img.getpixel((40, 20)), (60, 15, 490, 30))       # color de la propia barra
    return img


def capturar(id_ventana: str, n: int, intervalo: float, ancho: int = 560,
             recorte=None) -> list[Image.Image]:
    """n capturas de la ventana, reescaladas a `ancho` píxeles.

    `recorte` (opcional): (izquierda, arriba, derecha, abajo) en píxeles de la
    ventana, para quedarse solo con la vista 3D.
    """
    fotogramas = []
    with tempfile.TemporaryDirectory() as tmp:
        for k in range(n):
            ruta = Path(tmp) / f"{k:03d}.png"
            subprocess.run(["import", "-window", id_ventana, str(ruta)], check=True,
                           capture_output=True)
            img = Image.open(ruta).convert("RGB")
            if recorte:
                img = img.crop(recorte)
            img = img.resize((ancho, int(img.height * ancho / img.width)))
            fotogramas.append(img if recorte else tapar_titulo(img))
            time.sleep(intervalo)
    return fotogramas


def guardar(fotogramas, destino: Path, fps: float, colores: int = 128) -> None:
    destino.parent.mkdir(parents=True, exist_ok=True)
    pal = [f.quantize(colors=colores, method=Image.Quantize.MEDIANCUT) for f in fotogramas]
    pal[0].save(destino, save_all=True, append_images=pal[1:], duration=int(1000 / fps), loop=0,
                optimize=True)
    print(f"{destino.relative_to(RAIZ)}: {len(fotogramas)} fotogramas, "
          f"{destino.stat().st_size / 1024:.0f} KiB")


def lanzar(argumentos: list[str], dominio: int) -> subprocess.Popen:
    entorno = {**os.environ, "QT_QPA_PLATFORM": "xcb", "ROS_DOMAIN_ID": str(dominio),
               "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
    return subprocess.Popen(["ros2", "launch", *argumentos], env=entorno,
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                            start_new_session=True)


def parar(proceso: subprocess.Popen) -> None:
    os.killpg(proceso.pid, 2)
    try:
        proceso.wait(timeout=15)
    except subprocess.TimeoutExpired:
        os.killpg(proceso.pid, 9)


def rviz_3_2():
    """Brazo del 3.2 moviéndose con senoides; TF efector y mujoco/efector superpuestos."""
    dominio = 81
    os.environ.update({"ROS_DOMAIN_ID": str(dominio), "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"})
    import rclpy
    from std_msgs.msg import Float64MultiArray
    import math
    import threading

    lanzamiento = lanzar(["ex_3_2_tf_rviz", "rviz.launch.py"], dominio)
    try:
        rclpy.init()
        nodo = rclpy.create_node("capturar_rviz")
        pub = nodo.create_publisher(Float64MultiArray, "/comandos", 10)
        fin = threading.Event()

        def mandos():
            t0 = time.monotonic()
            while not fin.is_set():
                t = time.monotonic() - t0
                pub.publish(Float64MultiArray(data=[0.8 * math.sin(1.5 * t),
                                                    -1.0 + 0.6 * math.sin(2.3 * t)]))
                time.sleep(0.02)

        hilo = threading.Thread(target=mandos)
        hilo.start()
        id_v = ventana("brazo.rviz - RViz")
        time.sleep(4.0)                                  # que RViz cargue el modelo
        fotogramas = capturar(id_v, 40, 0.1)
        fin.set()
        hilo.join()
        nodo.destroy_node()
        rclpy.shutdown()
    finally:
        parar(lanzamiento)
    guardar(fotogramas, RAIZ / "seccion_3_rosbridge/ex_3_2_tf_rviz/img/rviz.gif", fps=6)


def rviz_3_3():
    """Sensores del 3.3: láser, imagen de la cámara, TF de la IMU girando y cubo estimado."""
    lanzamiento = lanzar(["ex_3_3_sensores_ros", "sensores.launch.py", "rviz:=true", "semilla:=3"], 83)
    try:
        id_v = ventana("sensores.rviz - RViz")
        time.sleep(5.0)
        fotogramas = capturar(id_v, 36, 0.15)
    finally:
        parar(lanzamiento)
    guardar(fotogramas, RAIZ / "seccion_3_rosbridge/ex_3_3_sensores_ros/img/rviz.gif", fps=6)


def grabar_joint_states(dominio: int, segundos: float, accion=None) -> list[tuple[float, dict]]:
    """Graba /joint_states (sello simulado, {joint: posición}) durante `segundos` de reloj.

    `accion` (opcional) se ejecuta en un hilo al empezar (p. ej. enviar una trayectoria).
    """
    os.environ.update({"ROS_DOMAIN_ID": str(dominio), "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"})
    import threading
    import rclpy
    from sensor_msgs.msg import JointState
    rclpy.init()
    nodo = rclpy.create_node("grabar_joint_states")
    muestras = []
    nodo.create_subscription(
        JointState, "/joint_states",
        lambda m: muestras.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                                   dict(zip(m.name, m.position)))), 100)
    t0 = time.monotonic()
    while not muestras and time.monotonic() - t0 < 40:
        rclpy.spin_once(nodo, timeout_sec=0.05)
    hilo = threading.Thread(target=accion) if accion else None
    if hilo:
        hilo.start()
    t0 = time.monotonic()
    while time.monotonic() - t0 < segundos:
        rclpy.spin_once(nodo, timeout_sec=0.01)
    if hilo:
        hilo.join()
    nodo.destroy_node()
    rclpy.shutdown()
    return muestras


def reproducir(muestras, ruta_mjcf: Path, destino: Path, camara: dict, texto=None, fps=15,
               extra=None, colores=128) -> None:
    """Renderiza las muestras grabadas en el MJCF (qpos por nombre de joint, mj_forward).

    `extra(scene, m, d, t)` (opcional) añade geoms decorativas a la escena.
    """
    os.environ.setdefault("MUJOCO_GL", "egl")
    import mujoco
    import numpy as np
    from PIL import ImageDraw, ImageFont
    m = mujoco.MjModel.from_xml_path(str(ruta_mjcf))
    d = mujoco.MjData(m)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:], cam.distance, cam.azimuth, cam.elevation = (
        camara["lookat"], camara["distancia"], camara["azimut"], camara["elevacion"])
    fuente = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 16)
    t_ini, t_fin = muestras[0][0], muestras[-1][0]
    fotogramas = []
    with mujoco.Renderer(m, 360, 480) as r:
        for k in range(int((t_fin - t_ini) * fps)):
            t = t_ini + k / fps
            sello, q = min(muestras, key=lambda s: abs(s[0] - t))
            for nombre, valor in q.items():
                # Clave entera = índice de la joint (p. ej. una joint libre sin nombre).
                adr = m.jnt_qposadr[nombre] if isinstance(nombre, int) else m.joint(nombre).qposadr[0]
                if isinstance(valor, (list, tuple)):          # joint libre: 7 valores
                    d.qpos[adr:adr + len(valor)] = valor
                else:
                    d.qpos[adr] = valor
            mujoco.mj_forward(m, d)
            if "seguir" in camara:                         # cámara que sigue a un cuerpo
                cam.lookat[:] = d.body(camara["seguir"]).xpos
            r.update_scene(d, camera=cam)
            if extra:
                extra(r.scene, m, d, sello)
            img = Image.fromarray(r.render())
            if texto:
                dibujo = ImageDraw.Draw(img, "RGBA")
                dibujo.rectangle((4, 3, 476, 25), fill=(0, 0, 0, 140))
                # texto(t, q) o texto(t, q, d): con d se pueden mostrar magnitudes calculadas.
                args = (sello - t_ini, q, d) if texto.__code__.co_argcount == 3 else (sello - t_ini, q)
                dibujo.text((8, 5), texto(*args), font=fuente, fill=(255, 255, 255))
            fotogramas.append(img)
    guardar(fotogramas, destino, fps, colores)


def mujoco_4_1():
    """Trayectoria de enviar_trayectoria.py ejecutada en mujoco_ros2_control (headless)."""
    dominio = 87
    lanzamiento = lanzar(["ex_4_1_urdf_a_mjcf", "brazo.launch.py", "headless:=true"], dominio)
    try:
        def enviar():
            subprocess.run(["ros2", "run", "ex_4_1_urdf_a_mjcf", "enviar_trayectoria.py"],
                           env={**os.environ, "ROS_DOMAIN_ID": str(dominio)}, capture_output=True)
        muestras = grabar_joint_states(dominio, 6.0, enviar)
    finally:
        parar(lanzamiento)
    base = RAIZ / "seccion_4_ros2_control/ex_4_1_urdf_a_mjcf"
    reproducir(muestras, base / "mjcf/escena.xml", base / "img/trayectoria.gif",
               {"lookat": [0.4, 0, -0.2], "distancia": 2.2, "azimut": 90, "elevacion": -5},
               lambda t, q: f"t={t:4.2f} s  hombro={q['hombro']:+.2f}  codo={q['codo']:+.2f} rad")


def mujoco_4_2():
    """Secuencia de cambiar_modo: posición → esfuerzo (par 0, cae) → posición."""
    dominio = 90
    lanzamiento = lanzar(["ex_4_2_interfaces_mando", "brazo.launch.py", "headless:=true"], dominio)
    try:
        def ejecutar():
            subprocess.run(["ros2", "run", "ex_4_2_interfaces_mando", "cambiar_modo"],
                           env={**os.environ, "ROS_DOMAIN_ID": str(dominio)}, capture_output=True)
        muestras = grabar_joint_states(dominio, 12.0, ejecutar)
    finally:
        parar(lanzamiento)
    base = RAIZ / "seccion_4_ros2_control/ex_4_2_interfaces_mando"
    reproducir(muestras, base / "mjcf/escena.xml", base / "img/cambiar_modo.gif",
               {"lookat": [0.2, 0, -0.3], "distancia": 2.6, "azimut": 90, "elevacion": -5},
               lambda t, q: f"t={t:4.1f} s  hombro={q['hombro']:+.2f}  codo={q['codo']:+.2f} rad",
               fps=10)


def mujoco_4_3():
    """Controlador de impedancia: tres referencias; el brazo cede por la gravedad."""
    dominio = 91
    referencias = [((0.5, -0.5), 3.0), ((1.2, -1.4), 3.0), ((0.0, 0.0), 3.0)]
    lanzamiento = lanzar(["ex_4_3_controlador_impedancia", "impedancia.launch.py", "headless:=true"],
                         dominio)
    try:
        def mandar():
            import rclpy
            from std_msgs.msg import Float64MultiArray
            nodo = rclpy.create_node("mandar_referencias")
            pub = nodo.create_publisher(Float64MultiArray, "/impedancia/referencia", 10)
            for q, segundos in referencias:
                t0 = time.monotonic()
                while time.monotonic() - t0 < segundos:
                    pub.publish(Float64MultiArray(data=list(q)))
                    time.sleep(0.02)
            nodo.destroy_node()
        muestras = grabar_joint_states(dominio, 9.5, mandar)
    finally:
        parar(lanzamiento)
    base = RAIZ / "seccion_4_ros2_control/ex_4_3_controlador_impedancia"
    reproducir(muestras, RAIZ / "seccion_4_ros2_control/ex_4_2_interfaces_mando/mjcf/escena.xml",
               base / "img/impedancia.gif",
               {"lookat": [0.3, 0, -0.1], "distancia": 2.4, "azimut": 90, "elevacion": -5},
               lambda t, q: f"t={t:4.1f} s  hombro={q['hombro']:+.2f}  codo={q['codo']:+.2f} rad",
               fps=10)


def mujoco_4_4():
    """Sensor F/T: postura y flecha de la fuerza medida (/fuerza_muneca) en la muñeca."""
    dominio = 93
    os.environ.update({"ROS_DOMAIN_ID": str(dominio), "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"})
    lanzamiento = lanzar(["ex_4_4_plugin_fuerza", "brazo.launch.py", "headless:=true"], dominio)
    fuerzas = []
    try:
        def verificar():
            import rclpy
            import rclpy.executors
            from geometry_msgs.msg import WrenchStamped
            nodo = rclpy.create_node("grabar_wrench")
            nodo.create_subscription(
                WrenchStamped, "/fuerza_muneca",
                lambda m: fuerzas.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                                          (m.wrench.force.x, m.wrench.force.y, m.wrench.force.z),
                                          (m.wrench.torque.x, m.wrench.torque.y, m.wrench.torque.z))), 50)
            proc = subprocess.Popen(["ros2", "run", "ex_4_4_plugin_fuerza", "verificar_fuerza.py"],
                                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            ejecutor = rclpy.executors.SingleThreadedExecutor()   # este nodo, en este hilo
            ejecutor.add_node(nodo)
            while proc.poll() is None:
                ejecutor.spin_once(timeout_sec=0.05)
            ejecutor.remove_node(nodo)
            nodo.destroy_node()
        muestras = grabar_joint_states(dominio, 14.0, verificar)
    finally:
        parar(lanzamiento)
    import mujoco
    import numpy as np

    def flecha(scene, m, d, t):
        if not fuerzas or scene.ngeom >= scene.maxgeom:
            return
        _, f, _ = min(fuerzas, key=lambda x: abs(x[0] - t))
        p = d.site("muneca").xpos.copy()
        g = scene.geoms[scene.ngeom]
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_ARROW, np.zeros(3), np.zeros(3), np.zeros(9),
                            np.array([0.8, 0.2, 0.8, 1], np.float32))
        mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_ARROW, 0.012, p, p + 0.05 * np.array(f))
        scene.ngeom += 1

    def texto(t, q):
        _, f, tau = min(fuerzas, key=lambda x: abs(x[0] - (muestras[0][0] + t)))
        return f"Fz={f[2]:+.2f} N  τy={tau[1]:+.3f} N·m  q=({q['hombro']:+.2f}, {q['codo']:+.2f})"

    base = RAIZ / "seccion_4_ros2_control/ex_4_4_plugin_fuerza"
    reproducir(muestras, base / "mjcf/escena.xml", base / "img/fuerza.gif",
               {"lookat": [0.3, 0, -0.1], "distancia": 2.2, "azimut": 90, "elevacion": -5},
               texto, fps=10, extra=flecha)


def mujoco_5_1():
    """Pick & place real (headless) reproducido en el MJCF: brazo, pinza y cubo."""
    dominio = 97
    os.environ.update({"ROS_DOMAIN_ID": str(dominio), "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"})
    lanzamiento = lanzar(["ex_5_1_moveit_pick_place", "pick_place.launch.py", "headless:=true",
                          "rviz:=false"], dominio)
    cubo = []
    try:
        def grabar_cubo():
            import rclpy
            import rclpy.executors
            from mujoco_ros2_control_msgs.msg import FreeJointStateArray

            def al_llegar(msg):
                for o in msg.free_joints:
                    if o.name == "cubo":
                        p, q = o.pose.pose.position, o.pose.pose.orientation
                        cubo.append((msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                                     [p.x, p.y, p.z, q.w, q.x, q.y, q.z]))
            nodo = rclpy.create_node("grabar_cubo")
            nodo.create_subscription(FreeJointStateArray, "/estado_objetos", al_llegar, 50)
            ejecutor = rclpy.executors.SingleThreadedExecutor()
            ejecutor.add_node(nodo)
            t0 = time.monotonic()
            while time.monotonic() - t0 < 27.0:
                ejecutor.spin_once(timeout_sec=0.05)
            ejecutor.remove_node(nodo)
            nodo.destroy_node()
        muestras = grabar_joint_states(dominio, 27.0, grabar_cubo)
    finally:
        parar(lanzamiento)
    # Fusiona: a cada muestra de joint_states, la pose del cubo más cercana en el tiempo;
    # finger_joint2 sigue a finger_joint1 (igualdad del modelo de Menagerie).
    fusion = []
    for t, q in muestras:
        q = dict(q)
        if cubo:
            q["cubo"] = min(cubo, key=lambda c: abs(c[0] - t))[1]
        if "panda_finger_joint1" in q:
            q["panda_finger_joint2"] = q["panda_finger_joint1"]
        fusion.append((t, q))
    # Recorta el principio en reposo (el nodo pick_place arranca a los 8 s).
    inicio = next((i for i, (t, q) in enumerate(fusion)
                   if abs(q.get("panda_joint2", -0.785) + 0.785) > 0.01), 0)
    fusion = fusion[max(0, inicio - 20):]
    from ament_index_python.packages import get_package_share_directory
    mjcf = Path(get_package_share_directory("ex_5_1_moveit_pick_place")) / "mjcf/escena_panda.xml"
    base = RAIZ / "seccion_5_ecosistema/ex_5_1_moveit_pick_place"
    reproducir(fusion, mjcf, base / "img/pick_place.gif",
               {"lookat": [0.45, 0.0, 0.25], "distancia": 1.6, "azimut": 150, "elevacion": -25},
               lambda t, q: f"t={t:4.1f} s  cubo=({q['cubo'][0]:+.2f}, {q['cubo'][1]:+.2f}, "
                            f"{q['cubo'][2]:.2f}) m  pinza={q['panda_finger_joint1'] * 1000:.0f} mm",
               fps=10)


def mujoco_5_2():
    """MoveIt Servo: avance, lateral, bajada hasta frenar sobre la mesa (reproducción)."""
    dominio = 99
    lanzamiento = lanzar(["ex_5_2_moveit_servo", "servo.launch.py", "headless:=true",
                          "rviz:=false"], dominio)
    try:
        muestras = grabar_joint_states(dominio, 27.0)
    finally:
        parar(lanzamiento)
    fusion = []
    for t, q in muestras:
        q = dict(q)
        q["panda_finger_joint2"] = q.get("panda_finger_joint1", 0.04)
        fusion.append((t, q))
    inicio = next((i for i, (t, q) in enumerate(fusion)
                   if abs(q.get("panda_joint1", 0.0)) > 0.005 or
                   abs(q.get("panda_joint2", -0.785) + 0.785) > 0.005), 0)
    fusion = fusion[max(0, inicio - 10):]
    from ament_index_python.packages import get_package_share_directory
    mjcf = Path(get_package_share_directory("ex_5_1_moveit_pick_place")) / "mjcf/escena_panda.xml"

    def texto(t, q, d):
        tcp = d.body("hand").xpos.copy()
        tcp[2] -= 0.1034
        return (f"t={t:4.1f} s  TCP=({tcp[0]:.2f}, {tcp[1]:+.2f}, {tcp[2]:.2f}) m  "
                f"mesa: {max(tcp[2] - 0.2, 0) * 1000:.0f} mm")
    reproducir(fusion, mjcf, RAIZ / "seccion_5_ecosistema/ex_5_2_moveit_servo/img/servo.gif",
               {"lookat": [0.4, 0.0, 0.3], "distancia": 1.5, "azimut": 120, "elevacion": -15},
               texto, fps=10)


def mujoco_6_1():
    """Go2: paseo (recto, curva, parado) reproducido con /joint_states y /odom."""
    dominio = 100
    os.environ.update({"ROS_DOMAIN_ID": str(dominio), "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"})
    lanzamiento = lanzar(["ex_6_1_go2_trote", "go2.launch.py", "visor:=false", "paseo:=true"],
                         dominio)
    odom = []
    try:
        def grabar_odom():
            import rclpy
            import rclpy.executors
            from nav_msgs.msg import Odometry

            def al_llegar(msg):
                p, q = msg.pose.pose.position, msg.pose.pose.orientation
                odom.append((msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                             [p.x, p.y, p.z, q.w, q.x, q.y, q.z]))
            nodo = rclpy.create_node("grabar_odom")
            nodo.create_subscription(Odometry, "/odom", al_llegar, 50)
            ejecutor = rclpy.executors.SingleThreadedExecutor()
            ejecutor.add_node(nodo)
            t0 = time.monotonic()
            while time.monotonic() - t0 < 17.0:
                ejecutor.spin_once(timeout_sec=0.05)
            ejecutor.remove_node(nodo)
            nodo.destroy_node()
        muestras = grabar_joint_states(dominio, 17.0, grabar_odom)
    finally:
        parar(lanzamiento)
    fusion = []
    for t, q in muestras:
        q = dict(q)
        if odom:
            q[0] = min(odom, key=lambda o: abs(o[0] - t))[1]   # joint libre (índice 0)
        fusion.append((t, q))
    fusion = fusion[50:]                                         # sin el primer medio segundo
    from ament_index_python.packages import get_package_share_directory
    mjcf = Path(get_package_share_directory("ex_6_1_go2_trote")) / "mjcf/escena_go2.xml"

    def texto(t, q, d):
        b = q[0]
        yaw = math.atan2(2 * (b[3] * b[6] + b[4] * b[5]), 1 - 2 * (b[5] ** 2 + b[6] ** 2))
        return f"t={t:4.1f} s  x={b[0]:+.2f}  y={b[1]:+.2f} m  yaw={yaw:+.2f} rad  z={b[2]:.3f} m"
    import math
    reproducir(fusion, mjcf, RAIZ / "seccion_6_proyecto_final/ex_6_1_go2_trote/img/paseo.gif",
               # Cámara fija que abarca todo el paseo: el suelo no cambia entre fotogramas y
               # el GIF solo guarda la zona del robot (pesa mucho menos que con cámara móvil).
               {"lookat": [1.25, 0.45, 0.1], "distancia": 3.5, "azimut": 110, "elevacion": -30},
               texto, fps=8, colores=64)


def rviz_5_3():
    """TB3 + EasyNav: mapa, costmap inflado, láser, partículas del AMCL y camino planificado.

    Time-lapse: una captura por segundo durante toda la navegación por los waypoints.
    """
    lanzamiento = lanzar(["ex_5_3_turtlebot_easynav", "navegacion.launch.py", "rviz:=true",
                          "waypoints:=true"], 95)
    try:
        id_v = ventana("easynav_tb3.rviz - RViz")
        time.sleep(4.0)
        fotogramas = capturar(id_v, 70, 0.85, ancho=480, recorte=(465, 150, 1085, 765))
    finally:
        parar(lanzamiento)
    guardar(fotogramas, RAIZ / "seccion_5_ecosistema/ex_5_3_turtlebot_easynav/img/navegacion.gif",
            fps=8)


# ---------------------------------------------------------------------------
# Ejemplos con ROS cuya salida es texto o datos
# ---------------------------------------------------------------------------

def terminal_0_5():
    """compilar_fuente --mostrar y el resumen de tests_fuente (sin relanzar los tests)."""
    from generar_gifs import ejecutar, imagen_terminal
    base = RAIZ / "seccion_0_instalacion/ex_0_5_ros2_control_fuente"
    ordenes = ["ros2 run ex_0_5_ros2_control_fuente compilar_fuente --mostrar",
               "ros2 run ex_0_5_ros2_control_fuente tests_fuente --sin-ejecutar"]
    sesion = [(orden, ejecutar(orden.split())) for orden in ordenes]
    imagen_terminal(sesion, base / "img/compilar_fuente.png", max_col=120)


def terminal_0_6():
    """Diagnóstico completo de tutorial_diag (el informe se borra después)."""
    from generar_gifs import ejecutar, imagen_terminal
    base = RAIZ / "seccion_0_instalacion/ex_0_6_tutorial_diag"
    with tempfile.TemporaryDirectory() as tmp:
        informe = Path(tmp) / "informe_diag.md"
        salida = ejecutar(["ros2", "run", "tutorial_diag", "check", "--salida", str(informe)])
    # La ruta del informe temporal se muestra como la de por defecto (raíz del workspace).
    salida = re.sub(r"Informe: \S+", "Informe: /home/<usuario>/mujoco_tutorial/"
                    "informe_diag_<equipo>_<fecha>.md", salida)
    imagen_terminal([("ros2 run tutorial_diag check", salida)], base / "img/check.png",
                    max_col=110)


def terminal_versions():
    """tutorial_versions desde Python y desde C++ (hola_mujoco compara con versions.yaml)."""
    from generar_gifs import ejecutar, imagen_terminal
    base = RAIZ / "common/tutorial_versions"
    py = "from tutorial_versions import cargar; v = cargar(); print(v['mujoco']['c'], v['pip']['mujoco'])"
    sesion = [(f'python -c "{py}"', ejecutar([sys.executable, "-c", py])),
              ("ros2 run ex_0_4_hola_mujoco hola_mujoco | head -3",
               "\n".join(ejecutar(["ros2", "run", "ex_0_4_hola_mujoco", "hola_mujoco"]).splitlines()[:3]))]
    imagen_terminal(sesion, base / "img/uso.png")


def graficas_1_3():
    """Señales de simular_sensores --csv: ángulo estimado por cada sensor y velocidad."""
    import csv
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    base = RAIZ / "seccion_1_fundamentos/ex_1_3_actuadores_sensores"
    with tempfile.TemporaryDirectory() as tmp:
        ruta = Path(tmp) / "senales.csv"
        subprocess.run(["ros2", "run", "ex_1_3_actuadores_sensores", "simular_sensores",
                        "--csv", str(ruta), "--duracion", "10"], check=True, capture_output=True)
        with open(ruta) as f:
            filas = list(csv.DictReader(f))
    col = {k: [float(r[k]) for r in filas] for k in filas[0]}
    t = col["t"]
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(9, 6.4))
    a1.plot(t, col["theta_acc"], color="0.75", lw=0.8, label="acelerómetro")
    a1.plot(t, col["theta_gyro"], color="tab:orange", lw=1.2, label="giróscopo integrado (deriva)")
    a1.plot(t, col["theta_comp"], color="tab:green", lw=1.4, label="filtro complementario")
    a1.plot(t, col["theta_real"], "k--", lw=1.0, label="ángulo real")
    a1.set_ylabel("ángulo (rad)")
    a1.set_xlabel("tiempo simulado (s)")
    a1.legend(loc="upper right", fontsize=8, ncol=2)
    a1.set_title("Estimación del ángulo con sensores ruidosos (actuador motor, semilla 1)")
    a2.plot(t, col["omega_derivada"], color="0.6", lw=0.6, label="derivada del encoder")
    a2.plot(t, col["omega_filtrada"], color="tab:blue", lw=1.2, label="derivada + paso bajo")
    a2.plot(t, col["tacometro"], color="tab:purple", lw=0.8, alpha=0.8, label="tacómetro")
    a2.plot(t, col["omega_real"], "k--", lw=1.0, label="velocidad real")
    # Zoom de 1 s: se ven los saltos de la derivada del encoder (cuantización / dt).
    a2.set_xlim(1.5, 2.5)
    a2.set_ylim(-1, 6)
    a2.set_title("Velocidad (zoom de 1.5 a 2.5 s)", fontsize=10)
    a2.set_ylabel("velocidad (rad/s)")
    a2.set_xlabel("tiempo simulado (s)")
    a2.legend(loc="upper left", fontsize=8, ncol=2)
    for a in (a1, a2):
        a.grid(alpha=0.3)
    fig.tight_layout()
    destino = base / "img/senales.png"
    destino.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(destino, dpi=90)
    print(f"{destino.relative_to(RAIZ)}: PNG {destino.stat().st_size / 1024:.0f} KiB")


def mujoco_3_1():
    """Nodo simulador: reposo y luego /comandos = [0.5, -0.5] a 10 Hz (como el README)."""
    dominio = 101
    lanzamiento = lanzar(["ex_3_1_nodo_simulador", "simulador.launch.py"], dominio)
    try:
        def mandar():
            import rclpy
            from std_msgs.msg import Float64MultiArray
            nodo = rclpy.create_node("mandar_comandos")
            pub = nodo.create_publisher(Float64MultiArray, "/comandos", 10)
            time.sleep(1.0)
            for _ in range(40):                       # 4 s a 10 Hz
                pub.publish(Float64MultiArray(data=[0.5, -0.5]))
                time.sleep(0.1)
            nodo.destroy_node()
        muestras = grabar_joint_states(dominio, 5.5, mandar)
    finally:
        parar(lanzamiento)
    from ament_index_python.packages import get_package_share_directory
    mjcf = Path(get_package_share_directory("ex_3_1_nodo_simulador")) / "models/brazo.xml"
    reproducir(muestras, mjcf, RAIZ / "seccion_3_rosbridge/ex_3_1_nodo_simulador/img/simulador.gif",
               {"lookat": [0.3, 0, -0.3], "distancia": 2.4, "azimut": 90, "elevacion": -5},
               lambda t, q: f"t={t:5.2f} s  hombro={q['hombro']:+.3f}  codo={q['codo']:+.3f} rad",
               fps=10)


CAPTURAS = {"0.5": terminal_0_5, "0.6": terminal_0_6, "versiones": terminal_versions,
            "1.3": graficas_1_3, "3.1": mujoco_3_1, "3.2": rviz_3_2, "3.3": rviz_3_3, "4.1": mujoco_4_1, "4.2": mujoco_4_2,
            "4.3": mujoco_4_3, "4.4": mujoco_4_4, "5.1": mujoco_5_1, "5.2": mujoco_5_2, "5.3": rviz_5_3, "6.1": mujoco_6_1}

if __name__ == "__main__":
    for clave in sys.argv[1:] or CAPTURAS:
        CAPTURAS[clave]()
