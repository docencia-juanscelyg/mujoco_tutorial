#!/usr/bin/env python3
"""Genera el MJCF del ejemplo 6.1: Go2 de MuJoCo Menagerie sobre un suelo.

El modelo está en la caché de mujoco-menagerie (venv): se carga su scene.xml
(que incluye go2.xml) con MjSpec, se fijan rutas absolutas a las mallas y se
escribe un único XML que el nodo C++ puede cargar sin conocer la caché.
Se añaden marcas cada metro en el suelo para ver el avance en el visor y el GIF.

Se ejecuta al compilar (CMakeLists.txt) con el Python del venv:
    generar_escena_go2.py <salida.xml>
"""
import sys
from pathlib import Path

import mujoco
import mujoco_menagerie as mm


def construir() -> mujoco.MjSpec:
    ruta = Path(mm.get("unitree_go2").path())
    spec = mujoco.MjSpec.from_file(str(ruta / "scene.xml"))
    spec.meshdir = str(ruta / "assets")
    spec.modelname = "go2_trote"
    # Marcas decorativas en el suelo, sin colisiones (contype = conaffinity = 0).
    for x in range(-2, 9):
        spec.worldbody.add_geom(name=f"marca_{x + 2:02d}", type=mujoco.mjtGeom.mjGEOM_BOX,
                                pos=[x, 0, 0.001], size=[0.01, 1.0, 0.001],
                                rgba=[0.9, 0.9, 0.2, 0.6], contype=0, conaffinity=0)
    return spec


def main() -> int:
    salida = Path(sys.argv[1] if len(sys.argv) > 1 else "escena_go2.xml")
    spec = construir()
    spec.compile()
    salida.parent.mkdir(parents=True, exist_ok=True)
    salida.write_text(spec.to_xml())
    print(f"MJCF escrito en {salida}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
