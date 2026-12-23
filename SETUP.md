# Setup Guide — `semantic-amr-ros2-humble`

Step-by-step installation, isolated build, and launch guide for **Ubuntu 22.04 LTS +
ROS 2 Humble + Gazebo Classic 11** using **CycloneDDS** (`rmw_cyclonedds_cpp`).

> **Isolation rule:** Always unset `AMENT_PREFIX_PATH` before sourcing `/opt/ros/humble/setup.bash`
> so no other workspace on the machine (such as `~/ros2_ws`) leaks into this build or runtime.

## Option A — One-command automated setup (recommended)

```bash
# From a release archive:
mkdir -p ~/semantic_amr_ws
tar -xzf semantic-amr-ros2-humble-v1.0.2.tar.gz -C ~/semantic_amr_ws
cd ~/semantic_amr_ws
./scripts/setup_workspace.sh

# Or from git clone:
git clone https://github.com/codesbyahmad/semantic-amr-ros2-humble.git ~/semantic_amr_ws
cd ~/semantic_amr_ws
./scripts/setup_workspace.sh
```

## Option B — Manual step-by-step setup

### 1. Install ROS 2 Humble dependencies + CycloneDDS

```bash
sudo apt update
sudo apt install -y \
  python3-colcon-common-extensions python3-rosdep \
  ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control \
  ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-ros2controlcli \
  ros-humble-diff-drive-controller ros-humble-joint-state-broadcaster \
  ros-humble-robot-state-publisher ros-humble-xacro ros-humble-topic-tools \
  ros-humble-slam-toolbox ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-nav2-dwb-controller ros-humble-nav2-navfn-planner \
  ros-humble-nav2-lifecycle-manager ros-humble-nav2-bt-navigator \
  ros-humble-behaviortree-cpp-v3 ros-humble-cv-bridge ros-humble-image-transport \
  ros-humble-rviz2 ros-humble-tf2-tools ros-humble-rosbag2 \
  ros-humble-rmw-cyclonedds-cpp
sudo rosdep init 2>/dev/null || true
rosdep update
```

### 2. Clean isolated environment & build

```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH
source /opt/ros/humble/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

cd ~/semantic_amr_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

### 3. Verify workspace integrity

```bash
python3 scripts/validate_workspace.py
```

### 3b. Optional: enable quick-mode shortcuts

```bash
echo 'source ~/semantic_amr_ws/scripts/env_shortcuts.sh' >> ~/.bashrc
source ~/.bashrc
amr_help     # sim_up, gz_sim, sim_headless, rviz_up, go_to "bottle", sim_kill, ws_build, open_cad
```

Standalone wrappers (`./scripts/sim_up.sh`, `./scripts/go_to.sh "bottle"`, etc.) work without
editing `~/.bashrc`. On Windows, dot-source `. .\scripts\windows_shortcuts.ps1` or double-click
`scripts\open_cad.bat` to open `cad\mini_bot_assembly.FCStd` in FreeCAD.

### 4. Launch simulation

```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH
source /opt/ros/humble/setup.bash
source ~/semantic_amr_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

# Full GUI (Gazebo Classic 11 + RViz2 + SLAM Toolbox + Nav2 + semantic_mapper + fault_monitor)
ros2 launch mini_bot_bringup sim.launch.py use_sim:=true

# Headless (recommended on low-CPU VMs)
ros2 launch mini_bot_bringup sim.launch.py use_sim:=true gui:=false rviz:=false
```

### 5. Test semantic navigation & fault monitor

```bash
# Check lifecycle states
ros2 lifecycle get /bot_1/fault_monitor

# Query semantic object service
ros2 service call /bot_1/get_semantic_object \
  mini_bot_interfaces/srv/GetSemanticObject "{label: 'bottle', min_confidence: 0.3}"

# Send semantic navigation goal to Nav2
ros2 action send_goal /bot_1/resolve_semantic_goal \
  mini_bot_interfaces/action/ResolveSemanticGoal \
  "{query: 'go to the bottle', label: 'bottle', min_confidence: 0.3, nearest_to_robot: true}" \
  --feedback
```

### 6. Real robot bring-up (ESP32 micro-ROS + physical 2D LiDAR)

See `firmware/esp32_micro_ros/README.md` for wiring, flashing, and calibration, then run:

```bash
ros2 launch mini_bot_bringup real.launch.py \
  micro_ros_agent:=true micro_ros_transport:=udp4 micro_ros_port:=8888
```

### 7. Optional YOLOv8 detector (instead of built-in mock fallback)

```bash
pip3 install --user ultralytics
```

## Troubleshooting

- **`Transform data too old when converting from map to odom`:** ensure
  `export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` is set in every terminal.
- **No `/bot_1/map` in RViz2:** pull the latest `main`/`v1.0.2` (remaps `slam_toolbox` `/map` → `/bot_1/map`).
- **Stale meshes after pulling CAD updates:** run
  `colcon build --symlink-install --packages-select mini_bot_description`.
