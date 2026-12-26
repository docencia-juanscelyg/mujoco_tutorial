#!/usr/bin/env bash
# Crea el entorno virtual Python del tutorial con las versiones de versions.yaml.
#
#   bash tools/crear_venv.sh [RUTA_WS]
#
# Por defecto RUTA_WS es el workspace que contiene el repositorio
# (<ws>/src/mujoco_tutorial → <ws>), p. ej. ~/mujoco_tutorial.
#
# - --system-site-packages: cuando además se hace `source` de ROS, el venv ve rclpy
#   (necesario solo en los ejemplos con ROS). Los ejemplos Python sin ROS
#   funcionan con el venv activado y nada más.
# - COLCON_IGNORE dentro del venv: colcon no recorre site-packages.
# - Lanzador .venv/bin/colcon: con el venv activado, `colcon` es el colcon de apt
#   ejecutado con el Python del venv. Así los ejecutables Python que instala llevan
#   el venv en su shebang (pueden importar mujoco) y `colcon test` usa ese Python.
# - No usa sudo. Requiere python3-venv (apt).
set -euo pipefail

AQUI="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="${1:-$(cd "$AQUI/../../../../.." && pwd)}"   # tools → ex_0_3 → seccion_0 → repo → src → ws
VENV="$WS/.venv"
YAML="$AQUI/../../../versions.yaml"      # raíz del repositorio del tutorial

[[ -f "$YAML" ]] || { echo "No encuentro $YAML"; exit 1; }

# Lee las versiones pip de versions.yaml (python3-yaml, paquete de Ubuntu).
mapfile -t PAQUETES < <(python3 - "$YAML" <<'PY'
import sys, yaml
v = yaml.safe_load(open(sys.argv[1]))
assert v["pip"]["mujoco"] == v["mujoco"]["c"], "versions.yaml: pip.mujoco != mujoco.c"
for nombre, ver in v["pip"].items():
    print(f"{nombre}=={ver}")
PY
)

if [[ ! -d "$VENV" ]]; then
  python3 -m venv --system-site-packages "$VENV"
fi
touch "$VENV/COLCON_IGNORE"
"$VENV/bin/python" -m pip install --upgrade pip

# Cambio de versión de MuJoCo en un venv que ya existe: desde 4.0, el paquete
# "mujoco" se reparte en mujoco-core + mujoco-studio, que escriben en la misma
# carpeta site-packages/mujoco/. Si pip actualizase encima del mujoco anterior,
# al desinstalar el viejo borraría ficheros del nuevo (ImportError de
# mujoco._specs, FAQ #44). Por eso se desinstala antes si la versión no coincide.
MUJOCO_PEDIDO=$(printf '%s\n' "${PAQUETES[@]}" | sed -n 's/^mujoco==//p')
MUJOCO_ACTUAL=$("$VENV/bin/python" -m pip show mujoco 2>/dev/null | sed -n 's/^Version: //p' || true)
if [[ -n "$MUJOCO_ACTUAL" && "$MUJOCO_ACTUAL" != "$MUJOCO_PEDIDO" ]]; then
  echo "mujoco $MUJOCO_ACTUAL en el venv: se desinstala antes de instalar $MUJOCO_PEDIDO"
  "$VENV/bin/python" -m pip uninstall -y mujoco mujoco-core mujoco-studio mujoco-studio-wasm
fi

"$VENV/bin/python" -m pip install "${PAQUETES[@]}"

# Lanzador de colcon con el Python del venv. colcon (apt) está en las
# system-site-packages, visibles gracias a --system-site-packages. Como .venv/bin
# va delante en el PATH al activar el venv, `colcon` resuelve a este fichero.
cat > "$VENV/bin/colcon" <<EOF
#!$VENV/bin/python
# Generado por crear_venv.sh: colcon (apt) con el Python del venv.
import sys
from colcon_core.command import main
sys.exit(main())
EOF
chmod +x "$VENV/bin/colcon"

echo
echo "Venv listo en $VENV con: ${PAQUETES[*]}"
echo "Actívalo en cada terminal:"
echo "  source $VENV/bin/activate"
