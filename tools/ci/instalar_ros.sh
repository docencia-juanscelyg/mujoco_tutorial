#!/usr/bin/env bash
# Prepara un runner de GitHub Actions (Ubuntu 26.04) con ROS 2 Rolling por apt.
#
#   bash tools/ci/instalar_ros.sh [paquete-apt ...]
#
# 1. Configura el repositorio ros2-testing de packages.ros.org instalando el paquete
#    ros2-testing-apt-source, con la versión de versions.yaml (plataforma.ros_apt_source).
#    Hasta que los paquetes MuJoCo de resolute pasen a main, están en ros2-testing.
# 2. Instala las herramientas comunes (colcon, rosdep, venv, Mesa para EGL por software),
#    el RMW del tutorial (plataforma.rmw) y los paquetes apt que se pasen como argumentos.
# 3. Exporta RMW_IMPLEMENTATION a los pasos siguientes del trabajo ($GITHUB_ENV).
#
# Solo para el CI: usa sudo sin preguntar (el runner es una máquina desechable).
# Para instalar en tu equipo sigue docs/instalacion.md.
set -euo pipefail

AQUI="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
YAML="$AQUI/../../versions.yaml"

export DEBIAN_FRONTEND=noninteractive
sudo apt-get update -q
sudo apt-get install -y -q python3-yaml curl

plataforma() { python3 -c "import sys, yaml; print(yaml.safe_load(open(sys.argv[1]))['plataforma'][sys.argv[2]])" "$YAML" "$1"; }
VERSION=$(plataforma ros_apt_source)
RMW=$(plataforma rmw)                                   # p. ej. rmw_cyclonedds_cpp
DISTRO=$(plataforma ros_distro)
CODENAME=$(. /etc/os-release && echo "${UBUNTU_CODENAME:-$VERSION_CODENAME}")
DEB="ros2-testing-apt-source_${VERSION}.${CODENAME}_all.deb"
curl -fsSL -o "/tmp/$DEB" \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${VERSION}/${DEB}"
sudo apt-get install -y -q "/tmp/$DEB"
sudo apt-get update -q

# Mesa (libegl-mesa0, llvmpipe): EGL por software para los tests de render.
sudo apt-get install -y -q --no-install-recommends \
  git python3-venv python3-colcon-common-extensions python3-rosdep \
  libegl1 libegl-mesa0 libgl1-mesa-dri libgles2 \
  "ros-${DISTRO}-${RMW//_/-}" \
  "$@"

if [[ -n "${GITHUB_ENV:-}" ]]; then
  echo "RMW_IMPLEMENTATION=$RMW" >> "$GITHUB_ENV"
fi
