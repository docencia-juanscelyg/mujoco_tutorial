#!/usr/bin/env python3
"""Clona en ``<ws>/src/Thirdparty`` las dependencias que no hay por apt en Rolling.

Lee repositorio, rama y commit de la sección ``fuentes`` de ``versions.yaml``, así
que todos (alumnos y CI) compilan exactamente lo mismo:

    python3 tools/clonar_terceros.py                    # workspace = el que contiene el repo
    python3 tools/clonar_terceros.py --ws ~/mujoco_tutorial
    python3 tools/clonar_terceros.py easynav yaets      # solo algunas

Qué hace con cada entrada:
  - Clona solo el commit fijado (``git fetch --depth 1 <commit>``), sin historia.
  - Si la entrada tiene ``ruta`` (moveit2), hace un checkout disperso de esa carpeta.
  - Deja ``COLCON_IGNORE`` donde colcon no debe entrar: los modelos de ROBOTIS (no son
    un paquete ROS) y los paquetes de moveit_resources que el tutorial no usa.
  - Si la carpeta ya existe en el commit correcto, no toca nada. Si está en otro
    commit, la mueve al fijado.

No clona ``mujoco_ros2_control`` (lo hace ``compilar_fuente`` del ejemplo 0.5) ni
``gaitos`` (solo es referencia del 6.1; no se compila). Solo usa git y python3-yaml.
"""
import argparse
import subprocess
import sys
from pathlib import Path

import yaml

RAIZ = Path(__file__).resolve().parents[1]           # repositorio del tutorial
OMITIR = {
    "mujoco_ros2_control": "lo clona y compila compilar_fuente (ejemplo 0.5)",
    "gaitos": "solo es referencia del ejemplo 6.1, no se compila",
}
# Paquetes que se compilan dentro de cada repositorio; el resto lleva COLCON_IGNORE.
SOLO_PAQUETES = {"moveit_resources": {"panda_description", "panda_moveit_config"}}
# Repositorios que no son paquetes ROS: COLCON_IGNORE en la raíz.
SIN_COLCON = {"robotis_mujoco_menagerie"}


def git(*args: str, cwd: Path) -> str:
    """Ejecuta git y devuelve stdout; si falla, aborta mostrando el error."""
    r = subprocess.run(["git", *args], cwd=cwd, capture_output=True, text=True)
    if r.returncode != 0:
        sys.exit(f"git {' '.join(args)} falló en {cwd}:\n{r.stderr}")
    return r.stdout.strip()


def carpeta(entrada: dict) -> str:
    """Nombre de la carpeta: el del repositorio sin ``.git`` (moveit_servo → moveit2)."""
    return entrada["repo"].rstrip("/").rsplit("/", 1)[-1].removesuffix(".git")


def clonar(nombre: str, entrada: dict, destino_base: Path) -> None:
    destino = destino_base / carpeta(entrada)
    ref = entrada["ref"]
    if (destino / ".git").exists():
        if git("rev-parse", "HEAD", cwd=destino) == ref:
            print(f"= {nombre:26} ya está en {ref[:12]} ({destino.name})")
            return
        print(f"~ {nombre:26} en otro commit: se mueve a {ref[:12]}")
    else:
        print(f"+ {nombre:26} {entrada['repo']} @ {ref[:12]}")
        destino.mkdir(parents=True)
        git("init", "-q", cwd=destino)
        git("remote", "add", "origin", entrada["repo"], cwd=destino)
        if entrada.get("ruta"):
            # Checkout disperso: solo se descarga y se ve esa carpeta del repositorio.
            git("sparse-checkout", "set", entrada["ruta"], cwd=destino)
    # GitHub permite pedir un commit concreto; --depth 1 evita bajar la historia.
    git("fetch", "-q", "--depth", "1", "--filter=blob:none", "origin", ref, cwd=destino)
    git("checkout", "-q", "--detach", "FETCH_HEAD", cwd=destino)
    marcar_colcon_ignore(nombre, destino)


def marcar_colcon_ignore(nombre: str, destino: Path) -> None:
    if nombre in SIN_COLCON:
        (destino / "COLCON_IGNORE").touch()
    if nombre in SOLO_PAQUETES:
        for paquete in destino.iterdir():
            if (paquete / "package.xml").exists() and paquete.name not in SOLO_PAQUETES[nombre]:
                (paquete / "COLCON_IGNORE").touch()


def main(argv=None) -> int:
    fuentes = yaml.safe_load((RAIZ / "versions.yaml").read_text())["fuentes"]
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("nombres", nargs="*", choices=[*fuentes, []], default=[],
                        help="entradas de fuentes: en versions.yaml (por defecto, todas)")
    parser.add_argument("--ws", type=Path, default=RAIZ.parents[1],
                        help="raíz del workspace (por defecto, la que contiene el repo)")
    args = parser.parse_args(argv)

    destino_base = args.ws.expanduser().resolve() / "src" / "Thirdparty"
    for nombre in args.nombres or fuentes:
        if nombre in OMITIR and not args.nombres:
            print(f"- {nombre:26} se omite: {OMITIR[nombre]}")
            continue
        clonar(nombre, fuentes[nombre], destino_base)
    return 0


if __name__ == "__main__":
    sys.exit(main())
