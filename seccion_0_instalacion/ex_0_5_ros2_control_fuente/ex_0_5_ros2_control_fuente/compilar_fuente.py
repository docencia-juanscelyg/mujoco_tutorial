"""Ejemplo 0.5 — Clonar y compilar mujoco_ros2_control desde fuente (Release).

Qué hace:
  1. Lee de versions.yaml el repositorio y el tag (``fuentes.mujoco_ros2_control``).
  2. Si no existe, clona ese tag en ``<ws>/src/Thirdparty/mujoco_ros2_control``.
     Si existe, comprueba que está en el tag correcto.
  3. Compila con colcon en Release todos los paquetes del repositorio.

Desde ese momento, lo compilado en ``<ws>/install`` **tapa** (overlay) al
paquete apt de /opt/ros/rolling.

Uso (desde cualquier carpeta, con ROS, el venv y el workspace cargados):
    ros2 run ex_0_5_ros2_control_fuente compilar_fuente --mostrar   # solo imprime
    ros2 run ex_0_5_ros2_control_fuente compilar_fuente             # ejecuta (~1 min)
"""
import argparse
import shlex
import subprocess
import sys
from pathlib import Path

from tutorial_versions import cargar

from ex_0_5_ros2_control_fuente.espacio_trabajo import nombre_repo, ruta_thirdparty, ruta_ws

# Paquete "hoja" del repositorio: --packages-up-to lo compila a él y a todo lo
# que necesita (msgs, plugins, mujoco_ros2_control, demos, lidar 3D).
PAQUETE_FINAL = "mujoco_ros2_control_tests"


def ordenes(ws: Path, repo: str, ref: str, python: str = sys.executable) -> list[list[str]]:
    """Lista de órdenes, en orden, para clonar (si hace falta) y compilar.

    No ejecuta nada: así se pueden mostrar (--mostrar) y probar en tests.
    """
    destino = ruta_thirdparty(ws) / nombre_repo(repo)
    cmds = []
    if not destino.exists():
        # --depth 1: solo el último commit del tag, sin todo el historial.
        cmds.append(["git", "clone", "--depth", "1", "--branch", ref, repo, str(destino)])
    # `python -m colcon` con el Python del venv: los ejecutables Python que se
    # instalen tendrán ese intérprete en su shebang (ver docs/FAQ.md).
    cmds.append([python, "-m", "colcon", "build",
                 "--base-paths", str(ruta_thirdparty(ws)),     # solo src/Thirdparty
                 "--packages-up-to", PAQUETE_FINAL,
                 "--cmake-args", "-DCMAKE_BUILD_TYPE=Release"])  # optimizado
    return cmds


def tag_actual(destino: Path) -> str | None:
    """Tag en el que está el clon, o None si no está exactamente en un tag."""
    r = subprocess.run(["git", "-C", str(destino), "describe", "--tags", "--exact-match"],
                       capture_output=True, text=True)
    return r.stdout.strip() if r.returncode == 0 else None


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Compila mujoco_ros2_control desde fuente")
    parser.add_argument("--mostrar", action="store_true", help="solo imprimir las órdenes")
    args = parser.parse_args(argv)

    fuente = cargar()["fuentes"]["mujoco_ros2_control"]     # {"repo": ..., "ref": ...}
    ws = ruta_ws()
    destino = ruta_thirdparty(ws) / nombre_repo(fuente["repo"])
    print(f"workspace : {ws}\nrepo      : {fuente['repo']} @ {fuente['ref']}\n"
          f"destino   : {destino}")

    # Un clon en otra versión compilaría algo distinto de lo congelado.
    if destino.exists():
        tag = tag_actual(destino)
        if tag != fuente["ref"]:
            print(f"ERROR: {destino} está en '{tag}', se esperaba '{fuente['ref']}'. "
                  f"Haz: git -C {destino} fetch --tags && git -C {destino} checkout "
                  f"{fuente['ref']}")
            return 1

    for cmd in ordenes(ws, fuente["repo"], fuente["ref"]):
        print("$ (cd", ws, "&&", shlex.join(cmd) + ")", flush=True)
        # cwd=ws: colcon crea build/, install/ y log/ en la raíz del workspace.
        if not args.mostrar and subprocess.run(cmd, cwd=ws).returncode != 0:
            print("ERROR en la orden anterior (ver docs/FAQ.md)")
            return 1
    if not args.mostrar:
        print("\nHecho. Recarga el overlay:  source install/setup.bash\n"
              "Comprueba que usas la versión compilada:  ros2 pkg prefix mujoco_ros2_control")
    return 0


if __name__ == "__main__":
    sys.exit(main())
