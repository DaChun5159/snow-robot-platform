#!/usr/bin/env bash
set -euo pipefail

if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "ROS 2 Humble is not installed under /opt/ros/humble." >&2
  exit 1
fi

sudo apt update
sudo apt install -y \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-serial \
  ros-humble-robot-localization \
  ros-humble-robot-state-publisher \
  ros-humble-tf2-ros

echo "Runtime dependencies installed."
