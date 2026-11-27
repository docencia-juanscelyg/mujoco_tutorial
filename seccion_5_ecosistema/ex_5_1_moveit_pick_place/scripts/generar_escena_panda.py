#!/usr/bin/env python3
"""Genera el MJCF del ejemplo 5.1: Panda de Menagerie + mesa + cubo.

mujoco_ros2_control asocia cada joint del URDF con la joint del MJCF que se llama
IGUAL, y cada actuador con su joint. El Panda de Menagerie usa joint1..7 y
finger_joint1/2, y el URDF de moveit_resources usa panda_joint1..7 y
panda_finger_joint1/2. Con MjSpec (ejemplo 1.5) se adapta el modelo:

  1. Se renombran las joints. Actuadores e igualdades las referencian POR
     NOMBRE (target, name1, name2): hay que renombrar también esas referencias.
  2. La pinza: Menagerie la mueve con un tendón ("split") y ctrl 0–255. Se
     sustituye por un actuador de POSICIÓN en panda_finger_joint1 (0–0.04 m),
     que es lo que entiende mujoco_ros2_control. La igualdad de Menagerie
     mantiene finger_joint2 = finger_joint1.
  3. Mesa, cubo (cuerpo libre "cubo"), marca del destino y keyframe "listo"
     (la pose "ready" del SRDF de MoveIt, con la pinza abierta).

Se ejecuta al compilar (CMakeLists.txt) con el Python del venv:
    generar_escena_panda.py <salida.xml>
"""
import sys
from pathlib import Path

import mujoco
import mujoco_menagerie as mm

# Escena (m). La base del Panda está en el origen.
MESA_CENTRO, MESA_MEDIA = (0.5, 0.0, 0.1), (0.25, 0.4, 0.1)      # tablero a z = 0.2
CUBO_LADO = 0.04
CUBO_INICIO = (0.5, -0.2)
DESTINO = (0.5, 0.2)
LISTO = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]            # SRDF "ready"
KP_PINZA, FUERZA_PINZA = 1000.0, 40.0


def construir() -> mujoco.MjSpec:
    info = mm.get("franka_emika_panda")
    ruta = Path(info.path())
    spec = mujoco.MjSpec.from_file(str(ruta / "panda.xml"))
    # Rutas absolutas a las mallas: el XML generado vive en otro directorio.
    spec.meshdir = str(ruta / "assets")
    spec.modelname = "panda_pick_place"

    # 1. Nombres del URDF, en las joints y en todo lo que las nombra.
    def urdf(nombre: str) -> str:
        es_panda = nombre.startswith("joint") or nombre.startswith("finger_joint")
        return "panda_" + nombre if es_panda else nombre

    for j in spec.joints:
        j.name = urdf(j.name)
    for a in spec.actuators:
        a.target = urdf(a.target)
    for e in spec.equalities:
        e.name1, e.name2 = urdf(e.name1), urdf(e.name2)

    # 2. Pinza: fuera el tendón y su actuador; actuador de posición en finger_joint1.
    spec.delete(spec.actuator("actuator8"))
    spec.delete(spec.tendon("split"))
    pinza = spec.add_actuator(name="pinza", target="panda_finger_joint1",
                              trntype=mujoco.mjtTrn.mjTRN_JOINT)
    pinza.set_to_position(kp=KP_PINZA, kv=50.0)
    pinza.ctrlrange = [0.0, 0.04]
    pinza.forcerange = [-FUERZA_PINZA, FUERZA_PINZA]
    pinza.forcelimited = mujoco.mjtLimited.mjLIMITED_TRUE
    pinza.ctrllimited = mujoco.mjtLimited.mjLIMITED_TRUE

    # Contactos más rígidos para agarrar: cono elíptico e impratio alto (como
    # mjx_single_cube.xml de Menagerie) reducen el deslizamiento del cubo.
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 10

    # 3. Escena.
    mundo = spec.worldbody
    spec.add_texture(name="cuadros", type=mujoco.mjtTexture.mjTEXTURE_2D,
                     builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
                     rgb1=[0.25, 0.3, 0.35], rgb2=[0.35, 0.4, 0.45], width=512, height=512)
    suelo = spec.add_material(name="suelo", texrepeat=[6, 6])
    suelo.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "cuadros"
    mundo.add_light(pos=[0, 0, 3], dir=[0, 0, -1], diffuse=[0.8, 0.8, 0.8])
    mundo.add_geom(name="suelo", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[2, 2, 0.1],
                   material="suelo")
    mundo.add_geom(name="mesa", type=mujoco.mjtGeom.mjGEOM_BOX, pos=list(MESA_CENTRO),
                   size=list(MESA_MEDIA), rgba=[0.55, 0.4, 0.3, 1])
    z_cubo = MESA_CENTRO[2] + MESA_MEDIA[2] + CUBO_LADO / 2
    cubo = mundo.add_body(name="cubo", pos=[*CUBO_INICIO, z_cubo])
    cubo.add_freejoint(name="cubo")
    cubo.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[CUBO_LADO / 2] * 3, mass=0.1,
                  rgba=[0.85, 0.1, 0.1, 1], friction=[1.0, 0.01, 0.001], condim=4)
    # Marca del destino: decorativa, sin colisiones.
    mundo.add_geom(name="destino", type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                   pos=[*DESTINO, MESA_CENTRO[2] + MESA_MEDIA[2] + 0.001], size=[0.035, 0.001, 0],
                   rgba=[0.1, 0.8, 0.1, 0.6], contype=0, conaffinity=0)

    # Keyframe "listo": brazo en "ready", pinza abierta, cubo en su sitio.
    for k in list(spec.keys):
        spec.delete(k)
    m = spec.compile()
    qpos = m.qpos0.copy()
    for i, q in enumerate(LISTO):
        qpos[m.joint(f"panda_joint{i + 1}").qposadr[0]] = q
    for dedo in ("panda_finger_joint1", "panda_finger_joint2"):
        qpos[m.joint(dedo).qposadr[0]] = 0.04
    ctrl = [*LISTO, 0.04]
    spec.add_key(name="listo", qpos=qpos.tolist(), ctrl=ctrl)
    return spec


def main() -> int:
    salida = Path(sys.argv[1] if len(sys.argv) > 1 else "escena_panda.xml")
    spec = construir()
    spec.compile()
    salida.parent.mkdir(parents=True, exist_ok=True)
    salida.write_text(spec.to_xml())
    print(f"MJCF escrito en {salida}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
