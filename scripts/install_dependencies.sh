#!/usr/bin/env bash
# =============================================================================
# TARS Dependency Installer for Ubuntu (ROS 2 Humble / Jazzy)
# =============================================================================
set -euo pipefail

ROS_DISTRO_NAME="${ROS_DISTRO:-}"
if [ -z "$ROS_DISTRO_NAME" ]; then
  if [ -d "/opt/ros/jazzy" ]; then
    ROS_DISTRO_NAME="jazzy"
  elif [ -d "/opt/ros/humble" ]; then
    ROS_DISTRO_NAME="humble"
  else
    echo "[ERROR] No ROS 2 installation found in /opt/ros/{humble,jazzy}."
    echo "Please install ROS 2 Humble (Ubuntu 22.04) or Jazzy (Ubuntu 24.04) first."
    exit 1
  fi
fi

echo "[TARS] Detected ROS 2 distribution: ${ROS_DISTRO_NAME}"
sudo apt-get update

echo "[TARS] Installing TurtleBot3, Nav2, SLAM Toolbox, and audio libraries..."
sudo apt-get install -y \
  "ros-${ROS_DISTRO_NAME}-turtlebot3" \
  "ros-${ROS_DISTRO_NAME}-turtlebot3-simulations" \
  "ros-${ROS_DISTRO_NAME}-turtlebot3-navigation2" \
  "ros-${ROS_DISTRO_NAME}-navigation2" \
  "ros-${ROS_DISTRO_NAME}-nav2-bringup" \
  "ros-${ROS_DISTRO_NAME}-slam-toolbox" \
  "ros-${ROS_DISTRO_NAME}-rviz2" \
  python3-pip \
  python3-yaml \
  portaudio19-dev \
  libportaudio2 \
  wget \
  unzip

if [ "${ROS_DISTRO_NAME}" = "humble" ]; then
  sudo apt-get install -y "ros-humble-gazebo-ros-pkgs"
fi

echo "[TARS] Installing Python speech recognition packages (vosk, sounddevice)..."
pip3 install --user --break-system-packages vosk sounddevice PyYAML 2>/dev/null || \
  pip3 install --user vosk sounddevice PyYAML

echo "[TARS] Installation complete."
echo "Next steps:"
echo "  1. Run ./scripts/setup_vosk.sh"
echo "  2. export TURTLEBOT3_MODEL=burger"
echo "  3. Build workspace: cd ros2_ws && colcon build --symlink-install"
