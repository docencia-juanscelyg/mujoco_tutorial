#!/usr/bin/env bash
# Regenera mjcf/brazo_generado.xml a partir del URDF (xacro) con el conversor de
# mujoco_ros2_control. Necesita ROS, el workspace y el venv cargados (trimesh y
# obj2mjcf en el venv, ver versions.yaml).
#
#   bash scripts/generar_mjcf.sh
set -euo pipefail
AQUI="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT

# 1. xacro → URDF plano. mujoco_model da igual aquí: no se usa para convertir.
xacro "$AQUI/urdf/brazo.urdf.xacro" mujoco_model:=/no/usado.xml > "$TMP/brazo.urdf"

# 2. URDF → MJCF. -m: entradas que el URDF no expresa (opciones, actuadores).
CONVERSOR="$(ros2 pkg prefix mujoco_ros2_control)/lib/mujoco_ros2_control/make_mjcf_from_robot_description.py"
python "$CONVERSOR" --save_only -u "$TMP/brazo.urdf" -m "$AQUI/mjcf/entradas_mujoco.xml" -o "$TMP/salida"

# 3. Copiar el resultado con una cabecera de aviso.
{
  echo "<!-- GENERADO por scripts/generar_mjcf.sh a partir de urdf/brazo.urdf.xacro y mjcf/entradas_mujoco.xml."
  echo "     No editar a mano: modificar el URDF o las entradas y regenerar. -->"
  cat "$TMP/salida/mujoco_description_formatted.xml"
} > "$AQUI/mjcf/brazo_generado.xml"
echo "Generado $AQUI/mjcf/brazo_generado.xml"
