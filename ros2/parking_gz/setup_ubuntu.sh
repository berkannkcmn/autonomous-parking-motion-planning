#!/usr/bin/env bash
# One-time setup of the Gazebo front-end on Ubuntu 24.04 (native or WSL2), run with sudo/root.
#   sudo bash ros2/parking_gz/setup_ubuntu.sh            (from the repo root)
# Installs ROS 2 Jazzy + Gazebo Harmonic + the Python deps, links this package into ~/ros2_ws,
# builds it, downloads the Fuel models and builds the vehicle library.
# On WSL behind a network that blocks DNS (e.g. some campus networks) turn on a VPN such as WARP first.
set -eo pipefail
export DEBIAN_FRONTEND=noninteractive
PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
USER_HOME=$(getent passwd "${SUDO_USER:-$USER}" | cut -d: -f6)

echo "== locale + repositories"
apt-get update -qq && apt-get install -y -qq locales curl gnupg lsb-release software-properties-common mesa-utils >/dev/null
locale-gen en_US en_US.UTF-8 >/dev/null && update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
add-apt-repository -y universe >/dev/null
V=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F '"tag_name"' | awk -F'"' '{print $4}')
curl -sL -o /tmp/ros2-apt-source.deb \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${V}/ros2-apt-source_${V}.$(. /etc/os-release && echo "$VERSION_CODENAME")_all.deb"
dpkg -i /tmp/ros2-apt-source.deb >/dev/null && apt-get update -qq

echo "== ROS 2 Jazzy + Gazebo Harmonic (a few GB)"
apt-get install -y -q ros-jazzy-desktop ros-dev-tools ros-jazzy-ros-gz ros-jazzy-xacro >/dev/null
apt-get install -y -q python3-numpy python3-scipy python3-matplotlib python3-shapely python3-yaml \
  python3-pandas python3-tqdm python3-pytest python3-pil >/dev/null

if grep -qi microsoft /proc/version; then
  echo "== WSL: render OpenGL on the GPU (D3D12) instead of llvmpipe"
  printf 'export GALLIUM_DRIVER=d3d12\nexport MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA\n' > /etc/profile.d/wsl-gpu.sh
fi

echo "== colcon workspace (~/ros2_ws, this package symlinked)"
mkdir -p "$USER_HOME/ros2_ws/src"
ln -sfn "$PKG_DIR" "$USER_HOME/ros2_ws/src/parking_gz"
set +u
source /opt/ros/jazzy/setup.bash
(cd "$USER_HOME/ros2_ws" && colcon build --symlink-install)
grep -q 'ros/jazzy/setup.bash' "$USER_HOME/.bashrc" || echo 'source /opt/ros/jazzy/setup.bash' >> "$USER_HOME/.bashrc"
grep -q 'ros2_ws/install/setup.bash' "$USER_HOME/.bashrc" || echo "source $USER_HOME/ros2_ws/install/setup.bash" >> "$USER_HOME/.bashrc"
source "$USER_HOME/ros2_ws/install/setup.bash"

echo "== Fuel models + vehicle library"
ros2 run parking_gz build_vehicles --download

[ -n "$SUDO_USER" ] && chown -R "$SUDO_USER": "$USER_HOME/ros2_ws" "$USER_HOME/.gz" "$PKG_DIR/assets" 2>/dev/null || true
echo "done. Open a new terminal and run:  ros2 launch parking_gz park.launch.py scenario:=random"
