"""Ejemplo 0.3 — Abrir un robot de MuJoCo Menagerie desde el entorno virtual.

Ejemplo **sin ROS**: solo necesita el venv activado.

Qué hace, paso a paso:
  1. Muestra qué intérprete Python y qué ``mujoco`` se están usando. Es la
     forma rápida de saber si el venv está activado.
  2. Pide a ``mujoco_menagerie`` la ruta del MJCF de un robot. La primera vez
     lo descarga a ``~/.cache/mujoco_menagerie``.
  3. Compila el MJCF en un ``MjModel`` e imprime su tamaño (nq, nu).
  4. Abre el visor interactivo o, con ``--headless``, simula sin ventana.

Uso (con el venv activado):
    python abrir_menagerie.py                                  # visor, Panda
    python abrir_menagerie.py --robot universal_robots_ur5e
    python abrir_menagerie.py --headless 2000                  # 2000 pasos sin ventana

Equivalente con el visor de MuJoCo:
    python -m mujoco.viewer --mjcf="$(python -c 'import mujoco_menagerie as mm; \
        print(mm.get("franka_emika_panda").xml("scene"))')"
"""
import argparse
import sys

import mujoco


def ruta_escena(robot: str) -> str:
    """Devuelve la ruta al XML de la escena por defecto de un robot de Menagerie.

    ``mm.get(robot)`` solo lee metadatos (no descarga nada). Es
    ``info.xml(escena)`` quien descarga el robot si no está en la caché y
    devuelve la ruta local. La escena (``scene.xml``) incluye el robot más el
    suelo y la luz.
    """
    import mujoco_menagerie as mm   # import aquí: solo se paga si se usa

    info = mm.get(robot)
    return str(info.xml(info.default_scene))


def en_venv() -> bool:
    """True si este intérprete es el de un entorno virtual.

    En un venv, ``sys.prefix`` apunta al venv y ``sys.base_prefix`` al Python
    con el que se creó. Si son iguales, no estamos en un venv.
    """
    return sys.prefix != sys.base_prefix


def comprobar_entorno() -> list[str]:
    """Una línea de texto por cada pieza importante y de dónde se carga."""
    return [f"python  : {sys.executable}  ({'venv' if en_venv() else 'NO es un venv'})",
            f"mujoco  : {mujoco.__version__}  ({mujoco.__file__})"]


def simular_headless(modelo: mujoco.MjModel, pasos: int) -> float:
    """Avanza ``pasos`` pasos de física sin ventana y devuelve el tiempo simulado.

    - ``MjModel`` es la descripción constante (geometría, masas, timestep...).
    - ``MjData`` es el estado que cambia (posiciones, velocidades, tiempo...).
    - ``mj_step`` avanza ``modelo.opt.timestep`` segundos.
    """
    datos = mujoco.MjData(modelo)
    # Los robots de Menagerie suelen traer un keyframe "home" con una pose
    # razonable; sin él, el robot empieza en q = 0 y puede caerse.
    if modelo.nkey:
        mujoco.mj_resetDataKeyframe(modelo, datos, 0)
    for _ in range(pasos):
        mujoco.mj_step(modelo, datos)
    return datos.time


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Abre un robot de MuJoCo Menagerie")
    parser.add_argument("--robot", default="franka_emika_panda",
                        help="nombre en Menagerie (lista: mujoco_menagerie.names())")
    parser.add_argument("--headless", type=int, metavar="PASOS", default=0,
                        help="simular PASOS pasos sin abrir ventana")
    args = parser.parse_args(argv)

    print("\n".join(comprobar_entorno()))
    xml = ruta_escena(args.robot)
    modelo = mujoco.MjModel.from_xml_path(xml)     # compila el MJCF
    print(f"robot   : {args.robot}  nq={modelo.nq} nu={modelo.nu}  ({xml})")

    if args.headless:
        t = simular_headless(modelo, args.headless)
        print(f"headless: {args.headless} pasos, t_final={t:.3f} s")
        return 0

    # El visor necesita pantalla (DISPLAY o WAYLAND_DISPLAY). Se importa con
    # alias: un `import mujoco.viewer` dentro de main() convertiría `mujoco` en
    # variable local y rompería las líneas anteriores (ver docs/FAQ.md).
    import mujoco.viewer as visor
    visor.launch(modelo)     # bloquea hasta cerrar la ventana
    return 0


if __name__ == "__main__":
    sys.exit(main())
