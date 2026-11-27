"""Genera los GIF de "salida esperada" de los README (herramienta de mantenimiento).

Cada GIF reproduce SIN PANTALLA lo que muestra el visor de un ejemplo: se
simula lo mismo que el ejemplo, se renderiza cada fotograma con
``mujoco.Renderer`` (EGL) y se guarda con Pillow (``python3-pil``, que el venv
ve gracias a --system-site-packages).

Los ejemplos que solo escriben en la terminal llevan una imagen de terminal
(``imagen_terminal``) con su salida real, sin rutas ni nombres personales.
Alguno (2.5) genera una imagen fija en lugar de un GIF.

Uso (con el venv activado, sin ROS):
    python tools/generar_gifs.py                 # todos
    python tools/generar_gifs.py 1.1 1.4         # solo algunos
"""
import os

os.environ.setdefault("MUJOCO_GL", "egl")   # antes del primer import de mujoco

import argparse  # noqa: E402
import getpass  # noqa: E402
import math  # noqa: E402
import socket  # noqa: E402
import subprocess  # noqa: E402
import sys  # noqa: E402
from pathlib import Path  # noqa: E402

import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image, ImageDraw, ImageFont  # noqa: E402

RAIZ = Path(__file__).resolve().parents[1]
ANCHO, ALTO, FPS = 480, 360, 15


# ---------------------------------------------------------------------------
# Utilidades comunes
# ---------------------------------------------------------------------------

def camara_libre(lookat, distancia, azimut, elevacion) -> mujoco.MjvCamera:
    """Cámara libre como la del visor: mira a ``lookat`` desde una esfera."""
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = lookat
    cam.distance, cam.azimuth, cam.elevation = distancia, azimut, elevacion
    return cam


def _fuente(tam: int):
    """DejaVu Sans (tiene θ y °); si no está, la fuente por defecto de Pillow."""
    ruta = Path("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf")
    return ImageFont.truetype(str(ruta), tam) if ruta.exists() else ImageFont.load_default(size=tam)


def rotulo(imagen: np.ndarray, texto: str, pos=(8, 6)) -> Image.Image:
    """Escribe ``texto`` sobre el fotograma, con fondo semitransparente."""
    img = Image.fromarray(imagen)
    dibujo = ImageDraw.Draw(img, "RGBA")
    fuente = _fuente(16)
    caja = dibujo.textbbox(pos, texto, font=fuente)
    dibujo.rectangle((caja[0] - 4, caja[1] - 3, caja[2] + 4, caja[3] + 3), fill=(0, 0, 0, 140))
    dibujo.text(pos, texto, font=fuente, fill=(255, 255, 255))
    return img


def guardar_gif(fotogramas: list[Image.Image], destino: Path, fps: int = FPS) -> None:
    """GIF en bucle a ``fps`` fotogramas por segundo, con paleta adaptativa (pesa menos)."""
    destino.parent.mkdir(parents=True, exist_ok=True)
    paleta = [f.convert("RGB").quantize(colors=128, method=Image.Quantize.MEDIANCUT)
              for f in fotogramas]
    paleta[0].save(destino, save_all=True, append_images=paleta[1:], duration=int(1000 / fps),
                   loop=0, optimize=True)
    print(f"{destino.relative_to(RAIZ)}: {len(fotogramas)} fotogramas, "
          f"{destino.stat().st_size / 1024:.0f} KiB")


def grabar(modelo, datos, segundos, avanzar, camara, texto=None, ancho=ANCHO, alto=ALTO,
           fps=FPS):
    """Bucle común: cada 1/fps s llama a ``avanzar(t)`` (que simula) y renderiza."""
    fotogramas = []
    mujoco.mj_forward(modelo, datos)       # poses válidas también en el primer fotograma
    with mujoco.Renderer(modelo, alto, ancho) as r:
        for k in range(int(segundos * fps)):
            avanzar(k / fps)
            r.update_scene(datos, camera=camara)
            img = r.render()
            fotogramas.append(rotulo(img, texto(datos)) if texto else Image.fromarray(img))
    return fotogramas


def simular_hasta(modelo, datos, t):
    """Avanza la física hasta el tiempo ``t`` (pasos enteros)."""
    while datos.time < t - 0.5 * modelo.opt.timestep:
        mujoco.mj_step(modelo, datos)


# ---------------------------------------------------------------------------
# Imagen de terminal (ejemplos cuya salida es solo texto)
# ---------------------------------------------------------------------------

def anonimizar(texto: str) -> str:
    """Quita rutas, usuario y equipo de quien genera la imagen.

    El workspace pasa a ser el genérico de los README, ``/home/<usuario>/mujoco_tutorial``.
    """
    ws = str(RAIZ.parents[1])                         # <ws>/src/mujoco_tutorial → <ws>
    texto = texto.replace(ws, "/home/<usuario>/mujoco_tutorial")
    texto = texto.replace(str(Path.home()), "/home/<usuario>")
    texto = texto.replace(socket.gethostname(), "<equipo>")
    return texto.replace(getpass.getuser(), "<usuario>")


def ejecutar(orden: list[str], **kw) -> str:
    """Salida (stdout + stderr) de una orden, como la vería la terminal."""
    r = subprocess.run(orden, capture_output=True, text=True, cwd=kw.pop("cwd", RAIZ), **kw)
    return r.stdout + r.stderr


# Colores de la terminal: fondo, texto, prompt y palabras de estado.
_COLORES = {"fondo": (30, 30, 36), "barra": (52, 52, 60), "texto": (220, 220, 220),
            "prompt": (120, 200, 120), "OK": (110, 210, 110), "AVISO": (230, 200, 80),
            "FALLO": (240, 100, 90), "ERROR": (240, 100, 90)}


def imagen_terminal(sesion: list[tuple[str, str]], destino: Path, max_col: int = 100) -> None:
    """PNG con aspecto de terminal: cada ``(orden, salida)`` como ``$ orden`` y su salida.

    Las líneas que contienen OK / AVISO / FALLO se colorean como en una terminal real.
    """
    fuente = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf", 14)
    lineas = []                                   # (texto, color)
    for orden, salida in sesion:
        lineas.append(("$ " + orden, _COLORES["prompt"]))
        for linea in anonimizar(salida).rstrip("\n").splitlines():
            linea = linea if len(linea) <= max_col else linea[:max_col - 1] + "…"
            color = next((c for clave, c in _COLORES.items()
                          if clave.isupper() and clave in linea), _COLORES["texto"])
            lineas.append((linea, color))
        lineas.append(("", _COLORES["texto"]))
    lineas.pop()
    alto_l = 19
    ancho = max(560, 24 + int(max(fuente.getlength(t) for t, _ in lineas)))
    alto = 30 + 14 + alto_l * len(lineas)
    img = Image.new("RGB", (ancho, alto), _COLORES["fondo"])
    dibujo = ImageDraw.Draw(img)
    dibujo.rectangle((0, 0, ancho, 26), fill=_COLORES["barra"])      # barra de título
    for i, c in enumerate([(240, 100, 90), (230, 200, 80), (110, 210, 110)]):
        dibujo.ellipse((10 + 20 * i, 8, 22 + 20 * i, 20), fill=c)
    for i, (texto, color) in enumerate(lineas):
        dibujo.text((12, 34 + alto_l * i), texto, font=fuente, fill=color)
    destino.parent.mkdir(parents=True, exist_ok=True)
    img.save(destino, optimize=True)
    print(f"{destino.relative_to(RAIZ)}: PNG {destino.stat().st_size / 1024:.0f} KiB")


# ---------------------------------------------------------------------------
# Un generador por ejemplo
# ---------------------------------------------------------------------------

def gif_0_2():
    """Robot de mujoco_ros2_control_demos yendo a [0.5, −0.5] rad (como mover_brazo).

    mujoco_ros2_control pasa el mando de position_controller a los actuadores
    <position> del MJCF; aquí se escribe ese mismo mando en d.ctrl.
    """
    import yaml
    distro = yaml.safe_load((RAIZ / "versions.yaml").read_text())["plataforma"]["ros_distro"]
    escena = Path(f"/opt/ros/{distro}/share/mujoco_ros2_control_demos/demo_resources/scenes/scene.xml")
    m = mujoco.MjModel.from_xml_path(str(escena))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)

    def avanzar(t):
        d.ctrl[:2] = [0.5, -0.5] if t >= 1.0 else [0.0, 0.0]   # 1 s quieto y luego el mando
        simular_hasta(m, d, t)

    cam = camara_libre([0.9, 0, -0.2], 2.6, 90, -10)
    texto = lambda d: (f"joint1={d.qpos[0]:+.2f}  joint2={d.qpos[1]:+.2f} rad"
                       f"   mando=[{d.ctrl[0]:+.1f}, {d.ctrl[1]:+.1f}]")
    return grabar(m, d, 4.0, avanzar, cam, texto), \
        RAIZ / "seccion_0_instalacion/ex_0_2_paquetes_apt/img/mover_brazo.gif"


def gif_0_3():
    """Panda de Menagerie en su pose "home" (abrir_menagerie.py), con la cámara girando."""
    import mujoco_menagerie as mm
    info = mm.get("franka_emika_panda")
    m = mujoco.MjModel.from_xml_path(str(info.xml(info.default_scene)))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    cam = camara_libre([0.2, 0, 0.45], 2.0, 120, -20)

    def avanzar(t):
        cam.azimuth = 120 + 360 * t / 6.0
        simular_hasta(m, d, t)

    # La cámara gira: cada fotograma cambia entero y el GIF pesa mucho. Menos
    # resolución y 10 fps lo dejan en un tamaño razonable.
    return grabar(m, d, 6.0, avanzar, cam, lambda d: "franka_emika_panda  (keyframe home)",
                  ancho=320, alto=240, fps=10), \
        RAIZ / "seccion_0_instalacion/ex_0_3_entorno_python/img/abrir_menagerie.gif", 10


def png_0_1():
    """Salida real de comprobar_requisitos.py (imagen de terminal)."""
    base = RAIZ / "seccion_0_instalacion/ex_0_1_requisitos"
    salida = ejecutar([sys.executable, "comprobar_requisitos.py"], cwd=base)
    destino = base / "img/comprobar_requisitos.png"
    imagen_terminal([("python comprobar_requisitos.py", salida)], destino)
    return None, destino


def gif_0_4():
    """Péndulo de hola_mujoco soltado a 90° (qpos = π/2), una oscilación completa."""
    base = RAIZ / "seccion_0_instalacion/ex_0_4_hola_mujoco"
    m = mujoco.MjModel.from_xml_path(str(base / "models/pendulo.xml"))
    d = mujoco.MjData(m)
    d.qpos[0] = math.pi / 2                       # como hola_mujoco.cpp
    cam = camara_libre([0, 0, -0.5], 3.0, 90, -5)
    texto = lambda d: f"t = {d.time:5.3f} s   qpos[0] = {d.qpos[0]:+.4f} rad"
    return grabar(m, d, 2.4, lambda t: simular_hasta(m, d, t), cam, texto), base / "img/hola_mujoco.gif"


def gif_2_1():
    """Brazo 3R estirando el codo: elipsoide de manipulabilidad de Jp y w = |det Jp|.

    Ejes del elipsoide = valores singulares de Jp (velocidad del efector por 1 rad/s
    en la dirección de cada vector singular). En q3 = 0 un eje se anula: singularidad.
    """
    base = RAIZ / "seccion_2_robotica/ex_2_1_jacobianos"
    m = mujoco.MjModel.from_xml_path(str(base / "models/brazo_3r.xml"))
    d = mujoco.MjData(m)
    efector = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "efector")
    jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
    escala, w = 0.35, [0.0]

    def avanzar(t):
        # q3 de 1.2 rad a 0 (codo estirado) y vuelta, en 6 s. Como en el 2.1, q2 = 0.3; q1 = 0.5
        # solo gira el brazo hacia la cámara: w = |det Jp| no depende de q1.
        d.qpos[:] = [0.5, 0.3, 0.6 * (1 + math.cos(2 * math.pi * t / 6.0))]
        mujoco.mj_forward(m, d)
        mujoco.mj_jacSite(m, d, jp, jr, efector)
        w[0] = abs(np.linalg.det(jp))

    def elipsoide(scene):
        u, sv, _ = np.linalg.svd(jp)
        if np.linalg.det(u) < 0:
            u[:, 2] *= -1                          # rotación propia (det = +1)
        tam = np.maximum(escala * sv, 0.003)
        mujoco.mjv_initGeom(scene.geoms[scene.ngeom], mujoco.mjtGeom.mjGEOM_ELLIPSOID, tam,
                            d.site_xpos[efector].copy(), u.flatten(),
                            np.array([0.1, 0.8, 0.3, 0.45], np.float32))
        scene.ngeom += 1

    cam = camara_libre([0.25, 0.15, 0.45], 1.9, 135, -20)
    fotogramas = []
    with mujoco.Renderer(m, ALTO, ANCHO) as r:
        for k in range(int(6.0 * FPS)):
            avanzar(k / FPS)
            r.update_scene(d, camera=cam)
            elipsoide(r.scene)
            fotogramas.append(rotulo(r.render(), f"q3 = {d.qpos[2]:4.2f} rad   w = |det Jp| = {w[0]:.5f}"))
    return fotogramas, base / "img/manipulabilidad.gif"


def gif_1_1():
    """Péndulo soltado a 60° en tiempo real (visor_pendulo.py / visor_pendulo)."""
    base = RAIZ / "seccion_1_fundamentos/ex_1_1_bucle_simulacion"
    m = mujoco.MjModel.from_xml_path(str(base / "models/pendulo.xml"))
    d = mujoco.MjData(m)
    d.qpos[0] = math.radians(60)
    mujoco.mj_forward(m, d)
    cam = camara_libre([0, 0, -0.55], 2.4, 90, -5)
    texto = lambda d: f"t = {d.time:4.2f} s   θ = {math.degrees(d.qpos[0]):+6.1f}°"
    return grabar(m, d, 4.2, lambda t: simular_hasta(m, d, t), cam, texto), base / "img/visor_pendulo.gif"


def gif_1_2():
    """Brazo de 2 GDL animado con senoides (cinematica_directa.py --visor)."""
    base = RAIZ / "seccion_1_fundamentos/ex_1_2_mjcf"
    m = mujoco.MjModel.from_xml_path(str(base / "models/brazo_2gdl.xml"))
    d = mujoco.MjData(m)
    efector = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "efector")

    def avanzar(t):
        d.qpos[:] = [1.2 * math.sin(0.5 * 2 * t), 1.5 * math.sin(0.8 * 2 * t)]
        mujoco.mj_forward(m, d)          # cinemática pura, sin mj_step

    cam = camara_libre([0.2, 0, 0.1], 2.2, 90, -55)
    texto = lambda d: (f"q=({d.qpos[0]:+.2f}, {d.qpos[1]:+.2f}) rad  "
                       f"efector=({d.site_xpos[efector][0]:+.2f}, {d.site_xpos[efector][1]:+.2f}) m")
    return grabar(m, d, 6.3, avanzar, cam, texto), base / "img/cinematica_directa.gif"


def gif_1_4():
    """Dos rampas: 20° (por debajo de atan 0.5 = 26.6°, quieta) y 30° (desliza)."""
    base = RAIZ / "seccion_1_fundamentos/ex_1_4_contactos"
    sys.path.insert(0, str(base))
    import caja_rampa as c

    paneles = []
    for grados in (20, 30):
        m = c.construir(math.radians(grados), 0.5)
        d = mujoco.MjData(m)
        c.colocar_caja(m, d, math.radians(grados))
        _, rot = c.rotacion_y(math.radians(grados))
        d.qpos[:3] += rot @ [0.8, 0.0, 0.0]         # la rampa sube hacia +X: empezar arriba
        mujoco.mj_forward(m, d)
        inicio = d.qpos[:3].copy()
        cam = camara_libre([0.0, 0, 0], 2.3, 90, -8)
        estado = "quieta" if grados < 26.6 else "desliza"
        texto = (lambda g, e, ini: lambda d: f"θ={g}°  {e}  s={1000 * np.linalg.norm(d.qpos[:3] - ini):6.1f} mm")(
            grados, estado, inicio)
        paneles.append(grabar(m, d, 1.6, lambda t, m=m, d=d: simular_hasta(m, d, t), cam, texto,
                              ancho=ANCHO // 2 + 80, alto=ALTO - 60))
    # Juntar los dos paneles lado a lado.
    fotogramas = []
    for izq, der in zip(*paneles):
        lienzo = Image.new("RGB", (izq.width + der.width, izq.height))
        lienzo.paste(izq, (0, 0))
        lienzo.paste(der, (izq.width, 0))
        fotogramas.append(lienzo)
    fotogramas += [fotogramas[-1]] * FPS          # pausa de 1 s al final
    return fotogramas, base / "img/caja_rampa.gif"


def gif_1_5():
    """Escena aleatoria (semilla 3) con el robot acoplado, avanzando y girando."""
    base = RAIZ / "seccion_1_fundamentos/ex_1_5_mjspec"
    sys.path.insert(0, str(base))
    import generador_escenas as g

    cfg = g.ConfigEscena()
    m = g.generar(cfg, 3, robot=True).compile()
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    cam = camara_libre([-1.3, -1.3, 0], 4.2, 60, -50)   # fija, sobre la zona de inicio

    def avanzar(t):
        d.ctrl[:] = [8.0, 8.0] if t < 3.0 else [4.0, 9.0]   # recto y luego curva a la izquierda
        simular_hasta(m, d, t)

    texto = lambda d: f"semilla 3   ruedas = [{d.ctrl[0]:.0f}, {d.ctrl[1]:.0f}] rad/s"
    return grabar(m, d, 6.0, avanzar, cam, texto), base / "img/generador_escenas.gif"


def esferas_en_escena(scene: mujoco.MjvScene, puntos, rgba, radio=0.006) -> None:
    """Añade esferas decorativas (no físicas) a la escena ya actualizada."""
    for p in puntos:
        if scene.ngeom >= scene.maxgeom:
            break
        mujoco.mjv_initGeom(scene.geoms[scene.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE,
                            np.array([radio, 0, 0]), np.asarray(p, float), np.eye(3).flatten(),
                            np.asarray(rgba, np.float32))
        scene.ngeom += 1


def gif_2_2():
    """Panda siguiendo el círculo con mink en modo dinámico; rastro del TCP en rojo."""
    base = RAIZ / "seccion_2_robotica/ex_2_2_cinematica_inversa"
    sys.path.insert(0, str(base / "python"))
    import seguir_circulo_mink as s
    m = s.cargar_panda()
    d = mujoco.MjData(m)
    seg = s.SeguidorCirculo(m)
    seg.reiniciar(d)
    objetivo = [seg.objetivo(t) for t in np.linspace(0, s.PERIODO, 60)]
    rastro = []
    cam = camara_libre(seg.centro, 1.3, 180, -10)       # de frente al plano YZ del círculo
    fotogramas = []
    with mujoco.Renderer(m, ALTO, ANCHO) as r:
        t = 0.0
        for k in range(int(4.5 * FPS)):
            t_fin = (k + 1) / FPS
            while t < t_fin - 1e-9:
                t += s.DT
                d.ctrl[:7] = seg.paso(t)[:7]
                while d.time < t - 1e-9:
                    mujoco.mj_step(m, d)
                rastro.append(d.site("tcp").xpos.copy())
            r.update_scene(d, camera=cam)
            esferas_en_escena(r.scene, objetivo, [0.2, 0.8, 0.2, 0.6], 0.004)
            esferas_en_escena(r.scene, rastro[::3], [0.9, 0.1, 0.1, 1.0], 0.005)
            err = 1000 * np.linalg.norm(d.site("tcp").xpos - seg.objetivo(t))
            fotogramas.append(rotulo(r.render(), f"t={t:4.2f} s   error TCP = {err:5.1f} mm"))
    return fotogramas, base / "img/seguir_circulo_mink.gif"


def gif_2_3():
    """PD (izquierda) frente a par calculado (derecha) ante el escalón."""
    base = RAIZ / "seccion_2_robotica/ex_2_3_control_articular"
    xml = str(base / "models/brazo_vertical.xml")
    q_ref = np.array([0.8, -0.6])
    paneles = []
    for nombre in ("PD", "par calculado"):
        m = mujoco.MjModel.from_xml_path(xml)
        d = mujoco.MjData(m)
        kp, kd = 100.0, 20.0

        def avanzar(t, m=m, d=d, nombre=nombre):
            while d.time < t - 0.5 * m.opt.timestep:
                mujoco.mj_step1(m, d)
                e = q_ref - d.qpos
                if nombre == "PD":
                    d.ctrl[:] = kp * e - kd * d.qvel
                else:
                    tau = np.zeros(2)
                    mujoco.mj_mulM(m, d, tau, kp * e - kd * d.qvel)
                    d.ctrl[:] = tau + d.qfrc_bias - d.qfrc_passive
                mujoco.mj_step2(m, d)

        cam = camara_libre([0.4, 0, -0.1], 2.0, 90, 0)
        texto = (lambda n: lambda d: f"{n}: q=({d.qpos[0]:+.2f}, {d.qpos[1]:+.2f})")(nombre)
        fot = grabar(m, d, 2.0, avanzar, cam, texto, ancho=ANCHO // 2 + 60, alto=ALTO - 40)
        # Fantasma del objetivo: brazo en q_ref dibujado con esferas.
        paneles.append(fot)
    fotogramas = []
    for izq, der in zip(*paneles):
        lienzo = Image.new("RGB", (izq.width + der.width, izq.height))
        lienzo.paste(izq, (0, 0))
        lienzo.paste(der, (izq.width, 0))
        fotogramas.append(lienzo)
    fotogramas += [fotogramas[-1]] * FPS
    return fotogramas, base / "img/comparar_controladores.gif"


def gif_2_4():
    """Brazo empujando la pared; flecha roja = fuerza de contacto."""
    base = RAIZ / "seccion_2_robotica/ex_2_4_espacio_operacional"
    sys.path.insert(0, str(base))
    import empujar_pared as e
    m = e.cargar()
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    site = m.site("efector").id
    ctrl = e.ControladorOSC()
    cam = camara_libre([0.45, 0, -0.1], 1.9, 60, -10)   # oblicua, del lado del brazo
    fotogramas = []
    with mujoco.Renderer(m, ALTO, ANCHO) as r:
        for k in range(int(6.0 * FPS)):
            t_fin = k / FPS
            while d.time < t_fin - 0.5 * m.opt.timestep:
                mujoco.mj_step1(m, d)
                ctrl.calcular(m, d, site, d.time)
                mujoco.mj_step2(m, d)
            r.update_scene(d, camera=cam)
            # Flecha roja: reacción de la pared sobre la punta (−X), 2 cm por newton.
            fuerza = d.sensordata[0]
            if fuerza > 0.1 and r.scene.ngeom < r.scene.maxgeom:
                punta = d.site_xpos[site].copy()
                g = r.scene.geoms[r.scene.ngeom]
                mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_ARROW, np.zeros(3), np.zeros(3),
                                    np.zeros(9), np.array([0.9, 0.1, 0.1, 1], np.float32))
                mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_ARROW, 0.012, punta,
                                     punta - np.array([0.02 * fuerza, 0, 0]))
                r.scene.ngeom += 1
            fotogramas.append(rotulo(r.render(),
                              f"t={d.time:4.2f} s   F={d.sensordata[0]:5.2f} N   "
                              f"z={d.site_xpos[site][2]:+.3f} m"))
    return fotogramas, base / "img/empujar_pared.gif"


def png_2_5():
    """Composición estática: vista lateral, RGB cenital, profundidad y máscara."""
    base = RAIZ / "seccion_2_robotica/ex_2_5_camaras"
    sys.path.insert(0, str(base))
    import localizar_cubo as l
    m = l.cargar()
    d = mujoco.MjData(m)
    l.colocar_cubo(m, d, 0)
    with mujoco.Renderer(m, l.ALTO, l.ANCHO) as r:
        r.update_scene(d, camera="lateral")
        lateral = r.render().copy()
        _, rgb, prof, mascara = l.localizar(m, d, r)
    p = (prof - prof.min()) / (np.ptp(prof) + 1e-9)
    imagenes = [(lateral, "escena (cámara lateral)"), (rgb, "cenital: RGB"),
                (np.repeat((255 * (1 - p)).astype(np.uint8)[..., None], 3, 2), "cenital: profundidad"),
                (np.repeat((255 * mascara).astype(np.uint8)[..., None], 3, 2), "máscara del rojo")]
    w, h = 320, 240
    lienzo = Image.new("RGB", (2 * w, 2 * h))
    for i, (img, texto) in enumerate(imagenes):
        lienzo.paste(rotulo(img, texto).resize((w, h)), ((i % 2) * w, (i // 2) * h))
    destino = base / "img/localizar_cubo.png"
    destino.parent.mkdir(parents=True, exist_ok=True)
    lienzo.save(destino)
    print(f"{destino.relative_to(RAIZ)}: PNG {destino.stat().st_size / 1024:.0f} KiB")
    return None, destino


def gif_3_4():
    """Secuencia de servicios del 3.4: añadir esferas, pausar, reanudar y reiniciar."""
    base = RAIZ / "seccion_3_rosbridge/ex_3_4_servicios_sim"
    sys.path.insert(0, str(base))
    from ex_3_4_servicios_sim.mundo import Mundo
    w = Mundo(str(base / "models/arena.xml"), semilla=2)
    guion = {0.3: "anadir", 0.9: "anadir", 1.5: "anadir", 2.4: "pausar", 3.2: "reanudar",
             4.2: "reiniciar"}
    cam = camara_libre([0, 0, 0.1], 3.0, 90, -35)
    estado = "en marcha"
    fotogramas = []
    r = mujoco.Renderer(w.m, ALTO, ANCHO)
    if True:
        for k in range(int(5.0 * FPS)):
            for t, accion in guion.items():
                if int(round(t * FPS)) == k:            # cada acción, en un único fotograma
                    if accion == "anadir":
                        w.anadir_esfera()
                        estado = f"~/anadir_objeto → {w.objetos[-1]}"
                        r.close()
                        r = mujoco.Renderer(w.m, ALTO, ANCHO)     # el modelo ha cambiado
                    elif accion == "pausar":
                        w.pausado, estado = True, "~/pausar data=true → en pausa"
                    elif accion == "reanudar":
                        w.pausado, estado = False, "~/pausar data=false → en marcha"
                    else:
                        w.reiniciar()
                        estado = "~/reiniciar → t = 0, sin objetos"
                        r.close()
                        r = mujoco.Renderer(w.m, ALTO, ANCHO)
            for _ in range(int(round(1 / FPS / w.m.opt.timestep))):
                w.paso()
            r.update_scene(w.d, camera=cam)
            fotogramas.append(rotulo(r.render(), f"t_sim={w.d.time:4.2f} s   {estado}"))
    r.close()
    return fotogramas, base / "img/servicios.gif"


GENERADORES = {"0.1": png_0_1, "0.2": gif_0_2, "0.4": gif_0_4, "2.1": gif_2_1, "0.3": gif_0_3, "1.1": gif_1_1, "1.2": gif_1_2,
               "1.4": gif_1_4, "1.5": gif_1_5, "2.2": gif_2_2, "2.3": gif_2_3,
               "2.4": gif_2_4, "2.5": png_2_5, "3.4": gif_3_4}


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Genera los GIF de los README")
    parser.add_argument("ejemplos", nargs="*", choices=[*GENERADORES, []], default=[])
    args = parser.parse_args(argv)
    for clave in args.ejemplos or GENERADORES:
        fotogramas, destino, *fps = GENERADORES[clave]()
        if fotogramas is not None:         # None: el generador ya guardó una imagen fija
            guardar_gif(fotogramas, destino, *fps)
    return 0


if __name__ == "__main__":
    sys.exit(main())
