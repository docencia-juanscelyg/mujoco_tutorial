"""MUJOCO_GL=egl antes de cualquier import de mujoco (render sin ventana)."""
import os

os.environ.setdefault("MUJOCO_GL", "egl")
