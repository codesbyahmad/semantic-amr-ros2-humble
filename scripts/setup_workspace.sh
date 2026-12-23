#!/usr/bin/env bash
# Automated, isolated setup script for semantic-amr-ros2-humble (Ubuntu 22.04 + ROS 2 Humble).
# Safe to re-run; never modifies other ROS 2 workspaces (e.g. ~/ros2_ws).
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
echo "==> Workspace: ${WS_DIR}"

if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "ERROR: /opt/ros/humble/setup.bash not found. Install ROS 2 Humble on Ubuntu 22.04 first." >&2
  exit 1
fi

echo "==> Installing required ROS 2 Humble apt packages..."
sudo apt update
sudo apt install -y \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-vcstool \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-gazebo-ros2-control \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  ros-humble-ros2controlcli \
  ros-humble-diff-drive-controller \
  ros-humble-joint-state-broadcaster \
  ros-humble-robot-state-publisher \
  ros-humble-xacro \
  ros-humble-topic-tools \
  ros-humble-slam-toolbox \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-nav2-dwb-controller \
  ros-humble-nav2-navfn-planner \
  ros-humble-nav2-lifecycle-manager \
  ros-humble-nav2-bt-navigator \
  ros-humble-behaviortree-cpp-v3 \
  ros-humble-cv-bridge \
  ros-humble-image-transport \
  ros-humble-rviz2 \
  ros-humble-tf2-tools \
  ros-humble-rosbag2 \
  ros-humble-rmw-cyclonedds-cpp

if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  sudo rosdep init || true
fi
rosdep update

echo "==> Sourcing ROS 2 Humble in a clean, isolated environment..."
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

cd "${WS_DIR}"
echo "==> Resolving package dependencies with rosdep..."
rosdep install --from-paths src --ignore-src -r -y

echo "==> Building all 8 packages with colcon..."
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

echo "==> Validating workspace contract..."
python3 scripts/validate_workspace.py

cat <<EOF

Setup complete! To launch in a clean terminal (isolated from other workspaces):

  unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH
  source /opt/ros/humble/setup.bash
  source "${WS_DIR}/install/setup.bash"
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

  # Full simulation (Gazebo Classic 11 + RViz2 + SLAM + Nav2 + perception + fault_monitor)
  ros2 launch mini_bot_bringup sim.launch.py use_sim:=true

  # Headless simulation (lighter CPU load)
  ros2 launch mini_bot_bringup sim.launch.py use_sim:=true gui:=false rviz:=false

  # Send a semantic navigation goal
  ros2 action send_goal /bot_1/resolve_semantic_goal \\
    mini_bot_interfaces/action/ResolveSemanticGoal \\
    "{query: 'go to the bottle', label: 'bottle', min_confidence: 0.3, nearest_to_robot: true}" --feedback
EOF
