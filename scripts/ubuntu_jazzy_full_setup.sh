#!/usr/bin/env bash
# =============================================================================
# One-Shot Setup for TARS on Fresh Ubuntu 24.04 (ROS 2 Jazzy)
# =============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

echo "============================================================"
echo " TARS One-Shot Setup (Ubuntu 24.04 + ROS 2 Jazzy)"
echo " Project directory: ${REPO_DIR}"
echo "============================================================"

# 1. Install ROS 2 Jazzy if not yet installed
if [ ! -d "/opt/ros/jazzy" ]; then
  echo "[1/5] Installing ROS 2 Jazzy Desktop..."
  sudo apt-get update
  sudo apt-get install -y software-properties-common curl
  sudo add-apt-repository universe -y
  sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    -o /usr/share/keyrings/ros-archive-keyring.gpg
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo "$UBUNTU_CODENAME") main" \
    | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
  sudo apt-get update
  sudo apt-get install -y ros-jazzy-desktop python3-colcon-common-extensions
else
  echo "[1/5] ROS 2 Jazzy already installed."
fi

# 2. Source ROS 2 Jazzy
set +u
source /opt/ros/jazzy/setup.bash
set -u

# 3. Install TARS dependencies (TurtleBot3, Nav2, SLAM Toolbox, Vosk, SoundDevice)
echo "[2/5] Installing TurtleBot3, Nav2, and Vosk dependencies..."
chmod +x "${REPO_DIR}/scripts/install_dependencies.sh" "${REPO_DIR}/scripts/setup_vosk.sh"
"${REPO_DIR}/scripts/install_dependencies.sh"

# 4. Download Vosk English model
echo "[3/5] Downloading Vosk offline speech model..."
"${REPO_DIR}/scripts/setup_vosk.sh"

# 5. Build ROS 2 workspace
echo "[4/5] Building ros2_ws with colcon..."
cd "${REPO_DIR}/ros2_ws"
colcon build --symlink-install

# 6. Configure ~/.bashrc (idempotent)
echo "[5/5] Updating ~/.bashrc..."
BASHRC="${HOME}/.bashrc"
grep -qxF "source /opt/ros/jazzy/setup.bash" "${BASHRC}" || echo "source /opt/ros/jazzy/setup.bash" >> "${BASHRC}"
grep -qxF "source ${REPO_DIR}/ros2_ws/install/setup.bash" "${BASHRC}" || echo "source ${REPO_DIR}/ros2_ws/install/setup.bash" >> "${BASHRC}"
grep -qxF "export TURTLEBOT3_MODEL=burger" "${BASHRC}" || echo "export TURTLEBOT3_MODEL=burger" >> "${BASHRC}"
grep -qxF "export LIBGL_ALWAYS_SOFTWARE=1" "${BASHRC}" || echo "export LIBGL_ALWAYS_SOFTWARE=1" >> "${BASHRC}"

echo "============================================================"
echo " Setup Complete!"
echo " Open a NEW terminal and run:"
echo "   ros2 launch tars_voice_nav tars_bringup.launch.py use_mic:=false launch_nav2:=true"
echo "============================================================"
