"""pytest carga este fichero ANTES que los tests.

MuJoCo elige el backend de OpenGL al importarse por primera vez: hay que fijar
MUJOCO_GL=egl (render sin ventana) antes de cualquier `import mujoco`.
"""
import os

os.environ.setdefault("MUJOCO_GL", "egl")
