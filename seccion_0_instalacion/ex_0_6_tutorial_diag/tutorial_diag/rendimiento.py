"""Sección "Rendimiento" del diagnóstico: ¿simula y renderiza con soltura?

Dos medidas con el Panda de MuJoCo Menagerie, sin ventana:

  tiempo real  Simula 5 s y calcula el factor de tiempo real
               RTF = tiempo simulado / tiempo de pared.
               RTF = 10 significa que 1 s de reloj simula 10 s.
               OK si RTF ≥ 10.
  render EGL   Renderiza fotogramas de 480×640 con mujoco.Renderer durante 2 s
               de reloj y calcula los fotogramas por segundo.
               OK si FPS ≥ 60.

MUJOCO_GL=egl debe fijarse ANTES del primer ``import mujoco`` del proceso:
MuJoCo elige el backend de OpenGL al importarse. ``check.py`` lo hace en su
primera línea.
"""
import time

import mujoco

from tutorial_diag.resultado import AVISO, FALLO, OK, Resultado

RTF_MIN = 10.0
FPS_MIN = 60.0
ROBOT = "franka_emika_panda"


def factor_tiempo_real(t_simulado: float, t_pared: float) -> float:
    """RTF = t_simulado / t_pared; ``inf`` si t_pared es 0."""
    return float("inf") if t_pared == 0 else t_simulado / t_pared


def _cargar_robot() -> tuple[mujoco.MjModel, mujoco.MjData]:
    """Carga la escena por defecto del robot y la pone en su keyframe 0 ("home")."""
    import mujoco_menagerie as mm

    info = mm.get(ROBOT)
    m = mujoco.MjModel.from_xml_path(str(info.xml(info.default_scene)))
    d = mujoco.MjData(m)
    if m.nkey:
        mujoco.mj_resetDataKeyframe(m, d, 0)
    return m, d


def medir_rtf(segundos_sim: float = 5.0) -> float:
    """Simula ``segundos_sim`` segundos y devuelve el RTF."""
    m, d = _cargar_robot()
    pasos = int(round(segundos_sim / m.opt.timestep))
    # perf_counter: el reloj de mayor resolución, pensado para medir duraciones.
    t0 = time.perf_counter()
    for _ in range(pasos):
        mujoco.mj_step(m, d)
    return factor_tiempo_real(d.time, time.perf_counter() - t0)


def medir_fps(segundos_pared: float = 2.0) -> float:
    """Renderiza 480×640 durante ``segundos_pared`` segundos y devuelve los FPS."""
    m, d = _cargar_robot()
    mujoco.mj_forward(m, d)     # calcula posiciones de cuerpos sin avanzar el tiempo
    n = 0
    # Renderer(modelo, alto, ancho) crea un contexto OpenGL offscreen; `with` lo libera.
    with mujoco.Renderer(m, 480, 640) as r:
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < segundos_pared:
            r.update_scene(d)   # copia el estado a la escena visual
            r.render()          # dibuja y devuelve la imagen (array alto×ancho×3)
            n += 1
        return n / (time.perf_counter() - t0)


def estado_umbral(valor: float, minimo: float, estricto: bool = True) -> str:
    """OK si ``valor >= minimo``. Si no, FALLO o, con ``estricto=False``, AVISO.

    El modo no estricto es el del CI (``check --ci``): los runners de GitHub no
    tienen GPU y renderizan por software, así que el FPS mide la máquina, no
    la instalación. Se informa igual, pero no cambia el veredicto.
    """
    if valor >= minimo:
        return OK
    return FALLO if estricto else AVISO


def comprobar_rendimiento(estricto: bool = True) -> list[Resultado]:
    """Las dos filas de la sección "Rendimiento"."""
    rtf, fps = medir_rtf(), medir_fps()
    return [
        Resultado("Rendimiento", "tiempo real", estado_umbral(rtf, RTF_MIN, estricto),
                  f"RTF={rtf:.1f} (mínimo {RTF_MIN})"),
        Resultado("Rendimiento", "render EGL", estado_umbral(fps, FPS_MIN, estricto),
                  f"FPS={fps:.1f} (mínimo {FPS_MIN})"),
    ]
