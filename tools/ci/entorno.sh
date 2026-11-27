# Entorno del tutorial para los pasos del CI (se carga con `source`, no se ejecuta).
#
#   source src/mujoco_tutorial/tools/ci/entorno.sh
#
# Mismo orden que en docs/instalacion.md: ROS 2, venv (para que `colcon` sea el
# lanzador del venv) y, si ya existe, el overlay del workspace.
# shellcheck disable=SC1091
source /opt/ros/rolling/setup.bash
source "$GITHUB_WORKSPACE/.venv/bin/activate"
if [[ -f "$GITHUB_WORKSPACE/install/setup.bash" ]]; then
  source "$GITHUB_WORKSPACE/install/setup.bash"
fi
cd "$GITHUB_WORKSPACE"
