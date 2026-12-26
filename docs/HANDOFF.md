# Handoff Guide — `semantic-amr-ros2-humble`

Single-source handoff document for the FYP workspace
**"A Fault-Tolerant, Sim-to-Real Semantic SLAM and Navigation Stack on ROS 2 Humble"**.

- **Team:** Ahmad Sheraz (70177829, Group Leader), Ahetsam Umer (70177744),
  Wassam Zaid (70177917) — BSRAI 5th Sem, Section B, The University of Lahore (UOL).
- **Target:** Ubuntu 22.04 LTS + ROS 2 Humble + Gazebo Classic 11.
- **Remote:** `origin` → `https://github.com/codesbyahmad/semantic-amr-ros2-humble.git` (branch `main`).
- **Status:** built and verified in live simulation on **Ubuntu 22.04.5 LTS + ROS 2 Humble +
  Gazebo Classic 11** (`~/semantic_amr_ws`, 8/8 packages built with `colcon build --symlink-install`).
  See [Live Verification Report (2026-12-23)](#12-live-verification-report-2026-12-23) below
  for verified commands, TF/topic list, PASS/FAIL table, fixes applied, sample bags/metrics,
  and remaining hardware-only steps.

---

## 1. Complete file inventory

Every file currently tracked/committed in the repository (56 files):

### Root
| File | Purpose |
|---|---|
| `.gitignore` | Ignores `build/`, `install/`, `log/`, `__pycache__/`, `*.bag`, `*.db3`, `*.mcap`, `.vscode/`, `.DS_Store`, runtime artifacts (`semantic_map.json`, `bags/`, `fault_bags/`, `metrics_output/`). |
| `README.md` | Workspace overview, release download & PDF links, stack, topic/TF contract, setup flow. |
| `SETUP.md` | Isolated Ubuntu 22.04 + ROS 2 Humble + CycloneDDS setup & troubleshooting guide. |

### Documentation (`docs/`)
| File | Purpose |
|---|---|
| `docs/PROPOSAL.pdf` | Formatted 7-page FYP proposal PDF with embedded 3-tier CAD renders & verified status. |
| `docs/SHORTCUTS_CHEATSHEET.pdf` | 1-page printable quick-mode shortcuts, teleop keypad, topics & troubleshooting desk card. |
| `docs/PROPOSAL.md` | FYP proposal: title, roster, abstract, problem statement, objectives, scope, architecture diagram, methodology, hardware BOM & budget (PKR), risk mitigation, 20–24 week timeline. |
| `docs/PAPER_OUTLINE.md` | IEEE two-column conference paper outline (LaTeX-ready) with Experiments 1–3 (sim-to-real parity, fault-recovery ablation, embedded Wi-Fi DDS profiling), tables/figures, reproducibility checklist. |
| `docs/TEAM_ROLES.md` | Module ownership table for all three members, shared contract rules, Git branch conventions (`main`, `feat/sim`, `feat/perception`, `feat/firmware`). |
| `docs/HANDOFF.md` | This file: inventory, install/build/launch commands, firmware steps, metrics workflow, TODO(AGY). |

### Firmware (`firmware/`)
| File | Purpose |
|---|---|
| `firmware/esp32_micro_ros/main.cpp` | ESP32 micro-ROS firmware: Wi-Fi (default) / serial transports, node `mini_bot_esp32` in `/bot_1`, publishes `odom`, `imu`, `joint_states`, subscribes `cmd_vel`; TB6612FNG + quadrature encoder ISRs, MPU6050, session reconnect, Twist timeout. |
| `firmware/esp32_micro_ros/README.md` | Firmware build (Arduino IDE, `micro_ros_arduino` `humble` branch), wiring table, transport setup, calibration checklist, TODO(hw) list. |

### Scripts (`scripts/`)
| File | Purpose |
|---|---|
| `scripts/setup_workspace.sh` | One-command isolated Ubuntu 22.04 + CycloneDDS dependency installer & colcon builder. |
| `scripts/env_shortcuts.sh` | Sourceable quick-mode launchers (`amr_env`, `sim_up`, `gz_sim`, `sim_headless`, `rviz_up`, `go_to`, `sim_kill`, `ws_build`, `open_cad`, `amr_help`). |
| `scripts/sim_up.sh` | Standalone wrapper for `env_shortcuts.sh sim_up`. |
| `scripts/gz_sim.sh` | Standalone wrapper for `env_shortcuts.sh gz_sim`. |
| `scripts/sim_headless.sh` | Standalone wrapper for `env_shortcuts.sh sim_headless`. |
| `scripts/rviz_up.sh` | Standalone wrapper for `env_shortcuts.sh rviz_up`. |
| `scripts/go_to.sh` | Standalone wrapper for `env_shortcuts.sh go_to`. |
| `scripts/sim_kill.sh` | Standalone wrapper for `env_shortcuts.sh sim_kill`. |
| `scripts/ws_build.sh` | Standalone wrapper for `env_shortcuts.sh ws_build`. |
| `scripts/open_cad.sh` | Standalone wrapper for `env_shortcuts.sh open_cad`. |
| `scripts/windows_shortcuts.ps1` | Windows PowerShell quick-mode helpers (`open_cad`, `open_proposal`, `open_repo`, `sync_repo`, `vm_ssh`, `vm_cmd`, and SSH-backed ROS 2 shortcuts). |
| `scripts/open_cad.bat` | Double-click Windows FreeCAD launcher for `cad\mini_bot_assembly.FCStd`. |
| `scripts/extract_metrics.py` | Standard-library-only bag/CSV metrics extractor for `sim_to_real`, `fault_ablation`, `embedded_profile`; writes `per_run.csv`, `summary.csv`, `summary.md`. |
| `scripts/validate_workspace.py` | Static validator (PyYAML + stdlib): layout, package.xml/CMake/setup.py, XML/Xacro geometry, YAML contract, Python AST (3.10), BT vs. Nav2 plugins, firmware API/constants, launch topology/conditions/remaps, metrics script hygiene, documentation contract. |

### `src/mini_bot_interfaces` (`ament_cmake`)
| File | Purpose |
|---|---|
| `src/mini_bot_interfaces/CMakeLists.txt` | Generates interfaces with `rosidl_generate_interfaces` (`action_msgs` dependency). |
| `src/mini_bot_interfaces/package.xml` | Package manifest (`rosidl_default_generators` / `rosidl_default_runtime`). |
| `src/mini_bot_interfaces/msg/SemanticObject.msg` | Single semantic object (id, label, confidence, pose, size, timestamps). |
| `src/mini_bot_interfaces/msg/SemanticMap.msg` | Header + map frame + `SemanticObject[]` + counts. |
| `src/mini_bot_interfaces/srv/GetSemanticObject.srv` | Query by id/label → object + `found` + message. |
| `src/mini_bot_interfaces/action/ResolveSemanticGoal.action` | Goal (query, min confidence, optional standoff), result (success, message, object, pose, path length), feedback (phase, distance remaining, current object). |

### `src/mini_bot_description` (`ament_cmake`)
| File | Purpose |
|---|---|
| `src/mini_bot_description/CMakeLists.txt` | Installs `urdf/` xacro files to `share/mini_bot_description`. |
| `src/mini_bot_description/package.xml` | Manifest with `xacro`, `robot_state_publisher`, `gazebo_ros` deps. |
| `src/mini_bot_description/urdf/mini_bot.urdf.xacro` | Robot model: links, joints, geometry (wheel radius 0.04 m, track 0.21 m, `base_link` z 0.075 m), inertials, materials; includes `ros2_control.xacro` + `gazebo_plugins.xacro` when `use_sim:=true`. |
| `src/mini_bot_description/urdf/gazebo_plugins.xacro` | Gazebo Classic plugins: `libgazebo_ros2_control.so` (`/bot_1`), ray LiDAR (`/bot_1/scan`), IMU (`/bot_1/imu`), camera (`/bot_1/camera/image_raw`, `camera_info`); remaps `/tf`, `/tf_static`, odom. |
| `src/mini_bot_description/urdf/ros2_control.xacro` | `ros2_control` `GazeboSystem` with `left_wheel_joint` / `right_wheel_joint` velocity command + position/velocity state interfaces. |

### `src/mini_bot_control` (`ament_cmake`)
| File | Purpose |
|---|---|
| `src/mini_bot_control/CMakeLists.txt` | Installs `config/`, `launch/`, `scripts/odom_tf_broadcaster.py` (as program). |
| `src/mini_bot_control/package.xml` | Manifest (`controller_manager`, `diff_drive_controller`, `joint_state_broadcaster`, `topic_tools`, ...). |
| `src/mini_bot_control/config/diff_drive_controller.yaml` | `/bot_1/controller_manager` (100 Hz), `joint_state_broadcaster`, `diff_drive_controller` (wheel names, 0.04 m / 0.21 m, frames `odom`/`base_footprint`, `use_stamped_vel: false`, `tf_frame_prefix_enable: false`, 0.35 m/s, 1.2 rad/s, 0.5 s timeout). |
| `src/mini_bot_control/launch/control.launch.py` | `use_sim` arg: sim → `spawner` (`joint_state_broadcaster diff_drive_controller`) + `topic_tools relay` `/bot_1/cmd_vel` → `/bot_1/diff_drive_controller/cmd_vel_unstamped`; real → `odom_tf_broadcaster.py`. |
| `src/mini_bot_control/scripts/odom_tf_broadcaster.py` | Real-mode bridge: `/bot_1/odom` (`nav_msgs/Odometry`) → TF `odom → base_footprint` on `/bot_1/tf`. |

### `src/mini_bot_slam` (`ament_python`)
| File | Purpose |
|---|---|
| `src/mini_bot_slam/package.xml` | Manifest. |
| `src/mini_bot_slam/setup.py` | Installs `config/` and `frontier_explorer` console script. |
| `src/mini_bot_slam/setup.cfg` | `ament_python` script dirs. |
| `src/mini_bot_slam/resource/mini_bot_slam` | ament index marker. |
| `src/mini_bot_slam/config/slam_toolbox_online_async.yaml` | `/bot_1/slam_toolbox` params: `scan_topic: /bot_1/scan`, frames `map`/`odom`/`base_footprint`, mapping mode, 0.05 m resolution. |
| `src/mini_bot_slam/mini_bot_slam/__init__.py` | Python package init. |
| `src/mini_bot_slam/mini_bot_slam/frontier_explorer.py` | Optional (`explore:=true`) frontier exploration: OccupancyGrid → numpy frontier BFS → `NavigateToPose` goals with blacklist, timeout and cancel guard. |

### `src/mini_bot_perception` (`ament_python`)
| File | Purpose |
|---|---|
| `src/mini_bot_perception/package.xml` | Manifest (`cv_bridge`, `python3-opencv`, `python3-numpy`, `tf2_ros`, `mini_bot_interfaces`, ...). |
| `src/mini_bot_perception/setup.py` | Installs `semantic_mapper` console script. |
| `src/mini_bot_perception/setup.cfg` | `ament_python` script dirs. |
| `src/mini_bot_perception/resource/mini_bot_perception` | ament index marker. |
| `src/mini_bot_perception/mini_bot_perception/__init__.py` | Python package init. |
| `src/mini_bot_perception/mini_bot_perception/semantic_mapper.py` | YOLOv8 (optional) + mock fallback detector, CameraInfo ground-plane projection, TF `map ← camera_optical_frame` w/ static fallback, merge radius 0.75 m, transient-local `/bot_1/semantic_map`, atomic `semantic_map.json`, `/bot_1/get_semantic_object` service. |

### `src/mini_bot_nav` (`ament_python`)
| File | Purpose |
|---|---|
| `src/mini_bot_nav/package.xml` | Manifest. |
| `src/mini_bot_nav/setup.py` | Installs `config/` and `semantic_goal_server` console script. |
| `src/mini_bot_nav/setup.cfg` | `ament_python` script dirs. |
| `src/mini_bot_nav/resource/mini_bot_nav` | ament index marker. |
| `src/mini_bot_nav/config/nav2_params.yaml` | Nav2 params for `/bot_1/bt_navigator`, `/bot_1/controller_server` (DWB, `max_vel_x: 0.30`), `/bot_1/planner_server` (NavFn), `/bot_1/behavior_server`, `/bot_1/local_costmap/local_costmap` (`odom`), `/bot_1/global_costmap/global_costmap` (`map`), `robot_radius: 0.18`, scan `/bot_1/scan` (`laser_frame`), `odom_topic: /bot_1/odom`, BT plugin list. |
| `src/mini_bot_nav/mini_bot_nav/__init__.py` | Python package init. |
| `src/mini_bot_nav/mini_bot_nav/semantic_goal_server.py` | Action server `/bot_1/resolve_semantic_goal`: resolves query against `/bot_1/semantic_map`, computes standoff pose 0.45 m in front of object, sends Nav2 `NavigateToPose`, forwards feedback, returns travel distance. |

### `src/mini_bot_bt` (`ament_cmake`)
| File | Purpose |
|---|---|
| `src/mini_bot_bt/CMakeLists.txt` | Builds `fault_monitor_node` (C++17, `rclcpp` + `rclcpp_lifecycle`) and installs `behavior_trees/`. |
| `src/mini_bot_bt/package.xml` | Manifest (`rclcpp`, `rclcpp_lifecycle`, `std_msgs`, `sensor_msgs`, `nav_msgs`, `rosbag2`, ...). |
| `src/mini_bot_bt/src/fault_monitor_node.cpp` | `FaultMonitorNode : rclcpp_lifecycle::LifecycleNode("fault_monitor")`: scan/odom liveness watchdog (1.5 s timeouts, 0.5 s period, 5 s startup grace), transient-local JSON status on `/bot_1/fault_monitor/status`, bounded detached `ros2 bag record` (`fault_bags/fault_<stamp>`, 15 s, ≥30 s interval). |
| `src/mini_bot_bt/behavior_trees/explore_and_recover.xml` | BehaviorTree.CPP `MainTree`: `RecoveryNode` + `PipelineSequence` (`RateController` → `ComputePathToPose` → `FollowPath`), recovery `RoundRobin` (`ClearEntireCostmap` global/local, `Spin`, `Wait`, `BackUp`) gated by `GoalUpdated`. |

### `src/mini_bot_bringup` (`ament_cmake`)
| File | Purpose |
|---|---|
| `src/mini_bot_bringup/CMakeLists.txt` | Installs `launch/`, `rviz/`, `worlds/`. |
| `src/mini_bot_bringup/package.xml` | Manifest with all runtime deps for sim/real launches (`micro_ros_agent` intentionally **not** listed — optional external install). |
| `src/mini_bot_bringup/launch/sim.launch.py` | Full simulation bring-up (args `gui`, `rviz`, `slam`, `perception`, `nav2`, `explore`, `world`, `semantic_map_json`): gzserver/gzclient, RSP, spawn_entity, control.launch.py, SLAM Toolbox, semantic_mapper, semantic_goal_server, frontier_explorer, Nav2 servers + lifecycle_manager + fault_monitor, RViz2. |
| `src/mini_bot_bringup/launch/real.launch.py` | Real-robot bring-up (args `rviz`, `slam`, `perception`, `nav2`, `explore`, `semantic_map_json`, `micro_ros_agent`, `micro_ros_transport`, `micro_ros_device`, `micro_ros_baud`, `micro_ros_port`): optional micro-ROS agent (serial/udp4), RSP, control.launch.py (`use_sim:=false`), same upper stack as sim. |
| `src/mini_bot_bringup/rviz/view_bot.rviz` | RViz2 config: fixed frame `map`, RobotModel (`/bot_1/robot_description`), LaserScan (`/bot_1/scan`), SLAM map, costmaps, plan, odom, TF, clicked point. |
| `src/mini_bot_bringup/worlds/arena.world` | Gazebo Classic SDF 1.6 arena: sun, ground plane, 4 walls, props (`prop_crate`, `prop_cylinder`, `prop_partition`, `prop_pedestal`), physics. |

---

## 2. Prerequisites — Ubuntu 22.04 + ROS 2 Humble

Install ROS 2 Humble Desktop (or `ros-base` + RViz2) following the official instructions
(enabled `universe`, ROS 2 apt repository):

```bash
# Locale / tools
sudo apt update && sudo apt install -y curl gnupg lsb-release software-properties-common
sudo add-apt-repository -y universe

# ROS 2 Humble apt source (if not already configured)
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
  http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update

# ROS 2 Humble base + build tools
sudo apt install -y ros-humble-desktop python3-colcon-common-extensions \
  python3-rosdep python3-pip python3-venv build-essential git
```

### Workspace apt packages

```bash
sudo apt install -y \
  ros-humble-ros-base \
  ros-humble-xacro \
  ros-humble-robot-state-publisher \
  ros-humble-rosidl-default-generators \
  ros-humble-rosidl-default-runtime \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-gazebo-plugins \
  ros-humble-gazebo-ros2-control \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  ros-humble-controller-manager \
  ros-humble-joint-state-broadcaster \
  ros-humble-diff-drive-controller \
  ros-humble-topic-tools \
  ros-humble-tf2-ros \
  ros-humble-slam-toolbox \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-nav2-common \
  ros-humble-nav2-msgs \
  ros-humble-rosbag2 \
  ros-humble-cv-bridge \
  ros-humble-vision-opencv \
  python3-numpy \
  python3-opencv
```

Notes:
- `ros-humble-navigation2` pulls `nav2_controller`, `nav2_planner`, `nav2_behaviors`,
  `nav2_bt_navigator`, `nav2_lifecycle_manager`, `nav2_msgs`; `ros-humble-nav2-common`
  provides `nav2_common` (`RewrittenYaml`).
- `ros-humble-rosbag2` provides the `ros2 bag` CLI (`rosbag2` package dependency).
- Optional DDS alternative for Experiment C: `sudo apt install ros-humble-rmw-cyclonedds-cpp`
  (select with `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`; default Fast DDS works out of the box).

### `rosdep`

```bash
sudo rosdep init      # only once per machine (skip if already initialised)
rosdep update
source /opt/ros/humble/setup.bash
cd ~/semantic-amr-ros2-humble       # or your clone path
rosdep install --from-paths src --ignore-src -r -y
```

### Optional: YOLOv8 (`ultralytics`)

`semantic_mapper` runs without YOLOv8 (deterministic mock fallback, `source: "mock"`).
For real detections on the laptop:

```bash
pip3 install --user ultralytics        # or inside a venv with --system-site-packages
# place weights (e.g. yolov8n.pt) in the working directory or pass a model path
python3 -c "import ultralytics; print(ultralytics.__version__)"
```

Check `semantic_mapper.py` parameters for the model path / class list and confidence threshold
before enabling real inference.

### Optional: micro-ROS agent (for `real.launch.py`)

`micro_ros_agent` is **not** a dependency of `mini_bot_bringup/package.xml`; install it
separately:

```bash
# Option A: apt binary, if available in your configured micro-ROS/ROS repo
sudo apt install -y ros-humble-micro-ros-agent

# Option B: build from source in a separate workspace (do not mix with this workspace)
sudo apt install -y ros-humble-ros-base ros-dev-tools
source /opt/ros/humble/setup.bash
mkdir -p ~/microros_ws/src && cd ~/microros_ws
git clone -b humble https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup
rosdep update && rosdep install --from-paths src --ignore-src -y
colcon build && source install/local_setup.bash
ros2 run micro_ros_setup create_agent_ws.sh
ros2 run micro_ros_setup build_agent.sh
source install/local_setup.bash
```

Serial permissions: `sudo usermod -aG dialout $USER` then log out/in (or fast-check with
`sudo chmod a+rw /dev/ttyUSB0`).

---

## 3. Build

```bash
source /opt/ros/humble/setup.bash
cd ~/semantic-amr-ros2-humble
rosdep install --from-paths src --ignore-src -r -y

colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

- Use a clean build after interface changes: `rm -rf build install log` then rebuild.
- Build a single package: `colcon build --symlink-install --packages-select mini_bot_bt`.
- Check for issues before building:
  `python3 scripts/validate_workspace.py` (must print `RESULT: PASS`).
- Every new terminal needs: `source /opt/ros/humble/setup.bash && source ~/semantic-amr-ros2-humble/install/setup.bash`.

---

## 4. Run — Simulation (Gazebo Classic 11 + RViz2)

```bash
source /opt/ros/humble/setup.bash
source ~/semantic-amr-ros2-humble/install/setup.bash
cd ~/semantic-amr-ros2-humble            # semantic_map.json and fault_bags/ land here

# Full stack (gazebo GUI + RViz2 + SLAM + perception + semantic goals + Nav2 + fault monitor)
ros2 launch mini_bot_bringup sim.launch.py

# Headless Gazebo, no RViz (CI / weak laptops)
ros2 launch mini_bot_bringup sim.launch.py gui:=false rviz:=false

# Optional frontier exploration (disable semantic goal server usage while exploring)
ros2 launch mini_bot_bringup sim.launch.py explore:=true

# Other useful overrides
ros2 launch mini_bot_bringup sim.launch.py world:=$PWD/src/mini_bot_bringup/worlds/arena.world \
  semantic_map_json:=$PWD/semantic_map.json
ros2 launch mini_bot_bringup sim.launch.py nav2:=false       # SLAM + perception only
ros2 launch mini_bot_bringup sim.launch.py slam:=false       # cmds only
```

Expected startup order: `gzserver` + `gzclient` → `robot_state_publisher` (`/bot_1`) →
`spawn_entity.py` (root namespace) spawns `mini_bot` → `gazebo_ros2_control` creates
`/bot_1/controller_manager` → `spawner` loads `joint_state_broadcaster` + `diff_drive_controller`
→ SLAM Toolbox, `semantic_mapper`, `semantic_goal_server` start → `lifecycle_manager_navigation`
configures/activates `controller_server`, `planner_server`, `behavior_server`, `bt_navigator`,
`fault_monitor` → RViz2 opens `view_bot.rviz`.

### Smoke checks (sim)

```bash
ros2 topic list | grep '^/bot_1/'                # scan, odom, imu, cmd_vel, map, joint_states, ...
ros2 control list_controllers -c /bot_1/controller_manager   # joint_state_broadcaster, diff_drive_controller active
ros2 lifecycle get /bot_1/fault_monitor          # active
ros2 topic echo /bot_1/fault_monitor/status --once
ros2 topic hz /bot_1/scan
ros2 run tf2_ros tf2_echo map base_footprint     # remap /tf if needed: -r /tf:=/bot_1/tf
ros2 action list | grep resolve_semantic_goal

# Drive manually (sim relay maps /bot_1/cmd_vel -> diff_drive_controller/cmd_vel_unstamped)
ros2 topic pub -r 10 /bot_1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.15}, angular: {z: 0.0}}"

# Send a semantic goal (after the map has objects from semantic_mapper)
ros2 action send_goal /bot_1/resolve_semantic_goal \
  mini_bot_interfaces/action/ResolveSemanticGoal "{query: 'red crate'}"

# Query the semantic map object store
ros2 service call /bot_1/get_semantic_object \
  mini_bot_interfaces/srv/GetSemanticObject "{query: 'crate'}"
```

### Manual RViz2

RViz2 is started by the launch files when `rviz:=true` (remapped to `/bot_1/tf`). To start it
manually:

```bash
rviz2 -d "$(ros2 pkg prefix mini_bot_bringup)/share/mini_bot_bringup/rviz/view_bot.rviz" \
  --ros-args -r __ns:=/bot_1 -r /tf:=/bot_1/tf -r /tf_static:=/bot_1/tf_static
```

---

## 5. Run — Real robot (ESP32 micro-ROS)

### 5.1 Flash the firmware

See `firmware/esp32_micro_ros/README.md` for wiring and Arduino IDE setup. Summary:

1. Install Arduino IDE + ESP32 board support; install `micro_ros_arduino` (`humble` branch) —
   or use the `micro_ros_arduino` library as described in its README.
2. Open `firmware/esp32_micro_ros/main.cpp`.
3. Edit `WIFI_SSID`, `WIFI_PASS`, `AGENT_IP` (laptop IP) and `AGENT_PORT` (8888 for UDP);
   keep `#define USE_WIFI_TRANSPORT 1` for Wi-Fi, set `0` for USB serial.
4. Verify pins against your wiring (`LEFT_PWM_PIN 25`, `LEFT_IN1_PIN 26`, `LEFT_IN2_PIN 27`,
   `RIGHT_PWM_PIN 14`, `RIGHT_IN1_PIN 12`, `RIGHT_IN2_PIN 13`, encoder pins 34/35 and 32/33,
   I2C SDA 21 / SCL 22, STBY 4, LED 2) and adjust `LEFT_ENCODER_SIGN` / `RIGHT_ENCODER_SIGN`
   if a wheel counts backwards.
5. Upload, open Serial Monitor (115200 baud for serial mode), confirm the node connects to
   the agent and `/bot_1/odom`, `/bot_1/imu`, `/bot_1/joint_states` publish at ~20 Hz.
6. Calibrate per the firmware README checklist (counts/rev, track width, velocity signs,
   IMU orientation, Twist timeout stop).

### 5.2 Start the micro-ROS agent

Either let `real.launch.py` start it (`micro_ros_agent:=true`) or run it manually:

```bash
# Wi-Fi UDP (matches firmware default USE_WIFI_TRANSPORT 1)
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888 -v4

# USB serial (firmware USE_WIFI_TRANSPORT 0, 115200 baud)
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200 -v4
```

### 5.3 Launch the real stack

```bash
source /opt/ros/humble/setup.bash
source ~/semantic-amr-ros2-humble/install/setup.bash

# Agent already running elsewhere (Wi-Fi UDP firmware)
ros2 launch mini_bot_bringup real.launch.py

# Let the launch file start the Wi-Fi UDP agent
ros2 launch mini_bot_bringup real.launch.py micro_ros_agent:=true \
  micro_ros_transport:=udp4 micro_ros_port:=8888

# Serial agent started by launch
ros2 launch mini_bot_bringup real.launch.py micro_ros_agent:=true \
  micro_ros_transport:=serial micro_ros_device:=/dev/ttyUSB0 micro_ros_baud:=115200

# Real robot, headless / no RViz2
ros2 launch mini_bot_bringup real.launch.py rviz:=false
```

`real.launch.py` runs `xacro ... use_sim:=false` (no `ros2_control`/Gazebo plugins),
starts `robot_state_publisher` in `/bot_1`, includes `control.launch.py use_sim:=false`
(→ `odom_tf_broadcaster.py` builds `odom → base_footprint` from `/bot_1/odom`), and starts
the same SLAM Toolbox, `semantic_mapper`, `semantic_goal_server`, Nav2 servers,
`lifecycle_manager_navigation`, `fault_monitor` and RViz2 as `sim.launch.py`.

---

## 6. Metrics extraction — `scripts/extract_metrics.py`

- Pure standard-library Python 3.10+ (no ROS 2 or third-party modules needed on the analysis
  machine). Run from the repository root or pass absolute paths.
- Inputs: rosbag2 **sqlite3** bags (directory containing `metadata.yaml` + `*.db3`) and/or
  telemetry CSV files. MCAP bags are rejected with a hint — convert them first:

```bash
# rosbag2 MCAP -> sqlite3 (see `ros2 bag convert --help` for Humble syntax)
cat > convert.yaml <<'YAML'
output_format: sqlite3
output_bag_file: converted_bag
YAML
ros2 bag convert -i original_mcap_bag -o convert.yaml
```

- Outputs (in `--out-dir`, default `metrics_output/`): `per_run.csv`, `summary.csv`,
  `summary.md`, plus the same Markdown summary printed to stdout. Exit codes: `0` = success,
  `1` = every run failed, `2` = CLI / write error.
- Manifest CSV header: `run_id,config,path[,goal_x,goal_y,fault_start,fault_end]`
  - `run_id` must be unique (duplicates are rejected); defaults to `run_NN` if omitted.
  - `config` is the condition label (e.g. `sim`, `real`, `B0_baseline`, `B2_full`).
  - `path` may be absolute or relative to the manifest directory.
  - Manifest values win over CLI defaults; per-input `--config`, `--run-id`, `--goal-x`,
    `--goal-y`, `--fault-start`, `--fault-end` apply to the following inputs.
  - `fault_start` / `fault_end` are wall-clock UNIX seconds and must be given as a pair.

### Experiment 1 — `sim_to_real` (Sim-to-Real Parity Benchmark)

```bash
python3 scripts/extract_metrics.py --experiment sim_to_real \
  --manifest metrics/sim_to_real.csv --out-dir metrics_output \
  --goal-tolerance 0.35
```

- Optional CLI fallback when the manifest has no `goal_x`/`goal_y`: `--goal-x X --goal-y Y`
  (otherwise the goal is taken from the last pose of the last `/bot_1/plan` message).
- Topics decoded from the bag: `/bot_1/odom` and `/ground_truth/odom`
  (`nav_msgs/msg/Odometry`), `/bot_1/tf` (`tf2_msgs/msg/TFMessage`, `map -> odom`),
  `/bot_1/plan` (`nav_msgs/msg/Path`), `/bot_1/map` (`nav_msgs/msg/OccupancyGrid` header info).
- Per-run columns include: `duration_sec`, `path_length_m`, `success`,
  `goal_latency_sec`, `goal_source` (`manifest` / `cli` / `last_plan` / `none`),
  `final_map_x`, `final_map_y`, `final_map_yaw_rad`, `final_distance_to_goal_m`,
  `odom_drift_map_correction_m`, `odom_drift_rms_m`, `odom_drift_final_m` (when
  `/ground_truth/odom` is present), `gt_available`, `map_tf_available`, message counts, `notes`.
- **Important:** nothing in the current sim launch publishes `/ground_truth/odom` yet. Until a
  ground-truth odometry source is added (see TODO(AGY-07)), sim runs will report
  `gt_available = false` and rely on `map -> odom` TF correction as the drift indicator.

### Experiment 2 — `fault_ablation` (Fault-Recovery Ablation)

```bash
python3 scripts/extract_metrics.py --experiment fault_ablation \
  --manifest metrics/fault_ablation.csv --out-dir metrics_output
```

- Fault window precedence: manifest `fault_start`/`fault_end` → CLI `--fault-start/--fault-end`
  → `/bot_1/fault_monitor/status` transitions (first `state=fault` to the next `recovered`/`ok`).
  `fault_source` records which one was used (`manifest`, `cli`, `fault_monitor_status`,
  `missing`).
- Metrics: `fault_start_sec`, `fault_end_sec`, `recovery_time_sec`, `stopped_fraction`,
  `stopped_during_fault`, `mean_speed_during_fault_mps`, `fault_events`,
  `bag_triggers` (count of `bag_triggered`/status transitions), `faults_observed` (list of
  fault names seen in the status JSON, e.g. `scan_timeout`, `odom_timeout`),
  `distance_before_fault_m`, `distance_after_fault_m`.
- The status JSON emitted by `fault_monitor` on `/bot_1/fault_monitor/status`
  (`std_msgs/msg/String`) looks like:
  `{"state":"fault","faults":["scan_timeout"],"active":true,"scan_age_sec":2.1,"odom_age_sec":0.1,"scan_timeout_sec":1.5,"odom_timeout_sec":1.5,"active_sec":12.3,"bag_triggered":true,"stamp_sec":...}`.
- Ablation conditions to record in `config`: `B0_baseline` (no lifecycle/BT recovery/bag),
  `B1_lifecycle_bt`, `B2_full` (adds `fault_monitor` + `rosbag2` capture).

### Experiment 3 — `embedded_profile` (Wi-Fi DDS + micro-ROS profiling)

```bash
python3 scripts/extract_metrics.py --experiment embedded_profile \
  --csv metrics/embedded_idle_wifi.csv   --config idle_wifi \
  --csv metrics/embedded_nav_wifi.csv    --config nav_wifi \
  --csv metrics/embedded_nav_serial.csv  --config nav_serial \
  --out-dir metrics_output
```

- Accepted CSV column aliases (extra columns are ignored):
  `latency_ms` or `rtt_ms`; `esp32_cpu_pct` or `cpu_pct`; `free_heap_bytes` or `free_heap_kb`
  (KB × 1024 normalised to bytes); `rssi_dbm`; `laptop_cpu_pct`; `laptop_rss_mb`
  (`%` signs and whitespace are stripped).
- Reported statistics per metric: count, mean, median, p95, p99, max, min — per run and pooled
  by `config` in `summary.csv` / `summary.md`.
- Suggested telemetry CSV header:
  `timestamp_ms,rtt_ms,esp32_cpu_pct,free_heap_bytes,rssi_dbm,laptop_cpu_pct,laptop_rss_mb`
  (collect on the ESP32 side for RTT/CPU/heap/RSSI and on the laptop for CPU/RSS while
  `ros2 launch mini_bot_bringup real.launch.py` is idle vs. navigating).

### Example metrics manifests

`metrics/sim_to_real.csv`:
```csv
run_id,config,path,goal_x,goal_y
sim_01,sim,bags/sim_01,1.8,0.4
sim_02,sim,bags/sim_02,
real_01,real,bags/real_01,1.8,0.4
```

`metrics/fault_ablation.csv`:
```csv
run_id,config,path,fault_start,fault_end
b0_01,B0_baseline,bags/b0_01,1730000012.0,1730000017.0
b1_01,B1_lifecycle_bt,bags/b1_01,
b2_01,B2_full,bags/b2_01,
```

### Recording bags (Ubuntu host)

```bash
ros2 bag record --storage sqlite3 -o bags/run_01 \
  /bot_1/scan /bot_1/odom /bot_1/imu /bot_1/cmd_vel /bot_1/tf /bot_1/tf_static \
  /bot_1/plan /bot_1/map /bot_1/joint_states /bot_1/fault_monitor/status \
  /bot_1/semantic_map /ground_truth/odom
```

`fault_monitor` records its own 15 s fault windows automatically into `fault_bags/fault_<stamp>`
(see `bag_topics` in `sim.launch.py` / `real.launch.py`).

---

## 7. Static validation

```bash
python3 scripts/validate_workspace.py          # full run, exit 0 = PASS
python3 scripts/validate_workspace.py -v       # print every passing check
python3 scripts/validate_workspace.py --skip-docs   # while editing docs
```

Requires Python 3.10+ with PyYAML (`pip install pyyaml`; `python3-yaml` on Ubuntu). It parses
every XML/Xacro/world/YAML file, AST-checks all Python files with `feature_version=(3, 10)`,
verifies the URDF/Xacro geometry and frame tree, controller/SLAM/Nav2 frame & topic contract,
BehaviorTree node ↔ `bt_navigator.plugin_lib_names` alignment, firmware constants/API use
(ESP32 `main.cpp`), launch-file topology/conditions/remaps (`sim.launch.py`,
`real.launch.py`, `control.launch.py`), metrics script purity, and the documentation contract
(roster/SAP IDs, budget figures, every file listed in this handoff).

The validator was last run on Windows (no ROS 2 installed):
`python scripts/validate_workspace.py --skip-docs` → **973/973 checks passed**; run the full
validator on the repository to confirm the documentation checks as well.

---

## 8. TODO(AGY) for Antigravity

Action items for **Antigravity (AGY)** and the team on the Ubuntu 22.04 + ROS 2 Humble host.
Each item is intentionally small and verifiable.

- **TODO(AGY-01) [DONE] — First dependency install and build.**
  Run the `apt` + `rosdep install --from-paths src --ignore-src -r -y` +
  `colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release` steps (Sections 2–3).
  Fix any compile errors (most likely: `fault_monitor_node.cpp` API details, missing includes
  in `mini_bot_bt`, `rclcpp_lifecycle` linkage). Record the exact `colcon` output in the PR.
- **TODO(AGY-02) [DONE] — Simulation smoke test.** `ros2 launch mini_bot_bringup sim.launch.py
  gui:=false rviz:=false`, then verify: `spawn_entity` finds `/bot_1/robot_description`;
  `/bot_1/controller_manager` lists `joint_state_broadcaster` and `diff_drive_controller` as
  active; `/bot_1/scan`, `/bot_1/odom`, `/bot_1/imu`, `/bot_1/camera/image_raw`,
  `/bot_1/joint_states` publish; SLAM Toolbox produces `/bot_1/map`; Nav2 lifecycle nodes and
  `/bot_1/fault_monitor` reach `active`; `/bot_1/tf` contains `map -> odom -> base_footprint`.
  Fix launch/runtime issues directly in `sim.launch.py`, `control.launch.py` or the YAML.
- **TODO(AGY-03) [DONE] — Verify BehaviorTree.CPP plugins at runtime.** Confirm
  `nav2_bt_navigator` loads every library in `plugin_lib_names` on Humble and that
  `default_nav_to_pose_bt_xml` (`explore_and_recover.xml`) loads; fix any plugin name that
  differs in the Humble apt build (the validator cross-checks tree node names against the list).
- **TODO(AGY-04) — Flash and calibrate the ESP32 firmware.** Follow
  `firmware/esp32_micro_ros/README.md`; set Wi-Fi SSID/password/agent IP; resolve every
  `TODO(hw)` marker in `firmware/esp32_micro_ros/main.cpp` (encoder signs, deadband, PI gains,
  MPU6050 offsets, LiDAR power); calibrate 2112 counts/rev and 0.21 m track width; confirm
  `/bot_1/odom`, `/bot_1/imu`, `/bot_1/joint_states` at ~20 Hz and `/bot_1/cmd_vel` stops the
  motors after 500 ms timeout. Update the README calibration table with measured values.
- **TODO(AGY-05) — Enable YOLOv8.** `pip3 install --user ultralytics`, fetch weights
  (e.g. `yolov8n.pt`), run `real.launch.py` or `sim.launch.py`, confirm
  `semantic_mapper` switches from `source: "mock"` to `source: "yolov8"`; tune confidence,
  the class list and the camera extrinsics fallback (`camera_mount_xyz` / `camera_mount_rpy`)
  against the real mount; verify `/bot_1/semantic_map` and `semantic_map.json`.
- **TODO(AGY-06) — Fault injection SOP + Experiment 2.** Script a reproducible way to stop
  `/bot_1/scan` and `/bot_1/odom` for 3–5 s (sim: pause/kill the sensor plugin or use a bag
  replay; real: disconnect LiDAR / power-cycle ESP32). Run `B0_baseline`, `B1_lifecycle_bt`,
  `B2_full`; confirm `fault_monitor` emits `state: "fault"` → `"recovered"`, triggers
  `ros2 bag record` into `fault_bags/` (check `bag_triggered`), and that
  `extract_metrics.py --experiment fault_ablation` parses the status transitions.
- **TODO(AGY-07) [DONE] — Ground-truth odometry for Experiment 1.** Add a ground-truth odometry
  source in simulation publishing `nav_msgs/msg/Odometry` on `/ground_truth/odom` (e.g. a
  `libgazebo_ros_p3d.so` plugin in `gazebo_plugins.xacro` or a small helper node) and include
  it in `bags/`. This populates `odom_drift_rms_m`, `odom_drift_final_m` and
  `odom_drift_map_correction_m`. For real runs, log measured start/goal coordinates and use
  the manifest `goal_x`/`goal_y`; record tape-measured ground truth in the notes.
- **TODO(AGY-08) — Run all three experiments and fill the paper.** Collect `metrics/*.csv`
  manifests and bags; run `scripts/extract_metrics.py` for `sim_to_real`, `fault_ablation`
  and `embedded_profile`; paste numbers into the tables of `docs/PAPER_OUTLINE.md`; write
  `path_length`/`success rate`/`goal latency`/`odometry drift` comparisons and the
  fault-recovery and embedded profiling discussions.
- **TODO(AGY-09) — Hardware procurement.** Order per `docs/PROPOSAL.md` BOM (Gazebo-only
  Rs. 0, base bot Rs. 8,000–11,500, full with new LiDAR Rs. 39,000–61,500 → Rs. 13,000–20,500
  per member); record actual prices and update the BOM.
- **TODO(AGY-10) — GitHub repository & push.** If `gh` is installed and authenticated on the
  Ubuntu host, run from the repo root:
  `gh repo create codesbyahmad/semantic-amr-ros2-humble --private --source=. --remote=origin --push`
  Otherwise add the remote and push (Section 11).
- **TODO(AGY-11) — Keep the validator green.** After every contract change run
  `python3 scripts/validate_workspace.py`; extend it (and `metrics/` manifests) when new
  frames, topics or experiments are added. Update this file's inventory when adding files.
- **TODO(AGY-12) — Refresh README status.** Replace the "not yet compiled/launched" note with
  the build + smoke-test status and actual ROS 2/Gazebo versions once verified.

---

## 9. Troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| `spawn_entity.py` times out waiting for `/bot_1/robot_description` | `robot_state_publisher` not running or xacro error | Run `xacro $(ros2 pkg prefix mini_bot_description)/share/mini_bot_description/urdf/mini_bot.urdf.xacro use_sim:=true` manually; check xacro output errors. |
| `Controller manager not available` from `spawner` | `gazebo_ros2_control` plugin not loaded or robot not spawned | Wait for `spawn_entity.py` to finish; check `/bot_1/controller_manager` exists; `gazebo_ros2_control` must receive `robot_description` (check `gazebo_plugins.xacro` remap). |
| Robot does not move on `/bot_1/cmd_vel` (sim) | `topic_tools relay` not running or wrong topic | Verify `ros2 node list | grep relay` and `ros2 topic info /bot_1/diff_drive_controller/cmd_vel_unstamped`; see `control.launch.py`. |
| Robot does not move on `/bot_1/cmd_vel` (real) | ESP32 not connected / wrong transport | `ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888 -v4` and watch for session creation; check `AGENT_IP` = laptop IP, same Wi-Fi, firewall UDP 8888. |
| `ros2 bag record` / `fault_monitor` bags missing | `ros2 bag` not on PATH of the launch environment | Ensure `ros-humble-rosbag2` is installed and `source install/setup.bash` was run; check `fault_bags/fault_*.log`. |
| Lifecycle nodes stuck `inactive` | One server failed to configure (bad param/YAML) | `ros2 lifecycle get /bot_1/<node>`; inspect `lifecycle_manager_navigation` log; check exact top-level YAML keys in `nav2_params.yaml` (`/bot_1/<node>`). |
| TF errors / `map` frame missing | `/tf` not remapped under `/bot_1` | Every TF node must remap `/tf:=/bot_1/tf` and `/tf_static:=/bot_1/tf_static`; RViz2 launched via launch file does this automatically. |
| `extract_metrics.py` fails with MCAP error | Bag recorded as MCAP | Convert to sqlite3 (`ros2 bag convert`) or record with `--storage sqlite3`. |
| `real.launch.py` complains `micro_ros_agent` not found | Optional agent not installed | Install it (Section 2) or run `real.launch.py` with the default `micro_ros_agent:=false` and start the agent manually. |
| YOLOv8 import error / slow | `ultralytics` not installed or no GPU | `semantic_mapper` falls back to mock (`source: "mock"`); install `ultralytics` into the same Python environment as ROS 2 or use mock for deterministic tests. |
| `semantic_goal_server` returns "object not found" | `/bot_1/semantic_map` empty or query mismatch | Echo `/bot_1/semantic_map`; rely on mock detections or wait for YOLOv8 detections; check `default_min_confidence` (0.30). |

---

## 10. Key conventions reference

| Item | Value |
|---|---|
| Namespace | `/bot_1` |
| TF topics | `/bot_1/tf`, `/bot_1/tf_static` (remapped from `/tf`, `/tf_static`) |
| Frames | `map`, `odom`, `base_footprint`, `base_link`, `left_wheel_link`, `right_wheel_link`, `caster_link`, `front_caster_link`, `imu_link`, `laser_frame`, `camera_link`, `camera_optical_frame` |
| Driven joints | `left_wheel_joint`, `right_wheel_joint` |
| Geometry | wheel radius 0.04 m, separation 0.21 m, `base_link` z 0.075 m, laser (0.04, 0, 0.05), camera (0.115, 0, 0.045), imu (0, 0, 0.045), `camera_optical_joint` rpy (-pi/2, 0, -pi/2) |
| Controller | `diff_drive_controller` 0.35 m/s, 1.2 rad/s, 0.5 s cmd timeout, 100 Hz, `use_stamped_vel: false` |
| Nav2 | DWB `max_vel_x: 0.30`, `robot_radius: 0.18`, `odom_topic: /bot_1/odom`, BT `explore_and_recover.xml` |
| Lifecycle | `lifecycle_manager_navigation`: autostart, `bond_timeout: 0.0`, nodes `controller_server`, `planner_server`, `behavior_server`, `bt_navigator`, `fault_monitor` |
| Semantic mapper params | `output_json` `semantic_map.json`, `mock_fallback` true, merge radius 0.75 m, camera fallback `[0.115, 0.0, 0.12]` / rpy `[-pi/2, 0, -pi/2]` |
| Firmware | `WHEEL_RADIUS_M 0.04f`, `TRACK_WIDTH_M 0.21f`, `COUNTS_PER_WHEEL_REV 2112`, `USE_WIFI_TRANSPORT 1`, node `mini_bot_esp32` in `/bot_1` |
| Git branches | `main`, `feat/sim`, `feat/perception`, `feat/firmware` |
| Remote | `origin` = `https://github.com/codesbyahmad/semantic-amr-ros2-humble.git` |

---

## 11. Git remote & push

The repository is already initialised on `main` with remote `origin` configured and the
initial commit created locally:

```
Initial scaffold: semantic-amr-ros2-humble FYP workspace & proposal
```

To publish it from a machine with GitHub credentials (the remote is already set):

```bash
git remote set-url origin https://github.com/codesbyahmad/semantic-amr-ros2-humble.git 2>/dev/null || git remote add origin https://github.com/codesbyahmad/semantic-amr-ros2-humble.git
git push -u origin main
```

Alternatively, with the GitHub CLI authenticated (`gh auth login`):

```bash
gh repo create codesbyahmad/semantic-amr-ros2-humble --private --source=. --remote=origin --push
```

Created branches for feature work (`git switch -c feat/sim`, `feat/perception`, `feat/firmware`)
should be pushed with `git push -u origin <branch>` and merged into `main` by pull request.

---

## 12. Live verification report (2026-12-23)

Verified inside `~/semantic_amr_ws` on **Ubuntu 22.04.5 LTS** (`ahmad-virtual-machine`),
**ROS 2 Humble**, **Gazebo Classic 11**, **OpenGL 4.3 (SVGA3D)**. Existing workspaces were
left untouched.

### Step-by-step PASS / FAIL table

| Step | Check | Result | Evidence |
| --- | --- | --- | --- |
| 1. Clone & sync | Repo on `main`, clean working tree | **PASS** | Remote `origin` → `https://github.com/codesbyahmad/semantic-amr-ros2-humble.git`, base commit `957ef92`. |
| 2. Dependencies & clean build | `rosdep check` + `colcon build --symlink-install` + `check_urdf` | **PASS** | `All system dependencies have been satisfied`; **8/8 packages finished** (48.7 s); `check_urdf` valid (`base_footprint` root, 10 links incl. `front_caster_link`). Installed runtime packages: `ros-humble-nav2-dwb-controller`, `ros-humble-nav2-navfn-planner`, `ros-humble-ros2controlcli`. |
| 3. Gazebo + RViz2 + TF | `arena.world`, robot spawn, RViz2 displays, TF chain, sensors, `/bot_1/cmd_vel` motion | **PASS** | Gazebo spawned `mini_bot`; `joint_state_broadcaster` and `diff_drive_controller` activated; RViz2 opened with Grid, RobotModel, TF, LaserScan, Camera (`/bot_1/camera/image_raw`), SLAM Map, Costmaps, Plan, Odometry. All 12 TF lookups OK; IMU `frame_id='imu_link'`, `rpy=(-0.00, 0.00, -0.00) deg`, `accel=(-0.01, 0.02, 9.80)`; LiDAR `360/360` finite rays; `/bot_1/cmd_vel` (`linear.x=0.25`) moved robot **0.3434 m**. |
| 4. SLAM, Nav2 & semantic mapping | `slam_toolbox` 2D grid, `semantic_mapper`, `ResolveSemanticGoal` → Nav2 | **PASS** *(see caveat)* | `/bot_1/map` live (`120×100` @ 0.05 m = `6.00×5.00 m`, no global `/map`); `semantic_mapper` (`detector: "mock"`, `ultralytics` not installed) publishes `/bot_1/semantic_map`, writes `semantic_map.json` (`chair_1`, `backpack_1`, `bottle_1`), serves `/bot_1/get_semantic_object`; all 5 lifecycle nodes reached `active [3]`; `ResolveSemanticGoal` (`label='bottle'`) drove **0.584 m** (`(0.000, 0.000) → (0.584, 0.000)`) with `slam_toolbox` active and reached target (`status=4`, `Reached 'bottle' (bottle_1).`). |
| 5. Fault recovery & `rosbag2` | Lifecycle `fault_monitor` timeout + bag capture; BT recovery with blocking box; `extract_metrics.py` | **PASS** | (a) `fault_monitor` (`active [3]`): killing `/bot_1/scan` relay triggered `fault` (`scan_timeout`, `bag_triggered=True`), recorded `fault_bags/fault_20261223_200312` (560.2 KiB, 1174 msgs, 5.02 s), and restoring scan triggered `recovered`. (b) Spawning `blocking_box` (`0.40×0.80×0.50 m`) at `(1.05, 0.0)` triggered `Failed to make progress`, cleared both `local_costmap` and `global_costmap` twice, escalated to `Spin` (`Turning 1.57 for spin behavior.`), and recorded `bags/bt_recovery_box_run` (4.8 MiB, 45.11 s, 10,967 msgs). (c) `scripts/extract_metrics.py` produced `per_run.csv`, `summary.csv`, and `summary.md` for all 3 bags. |
| 6. Handoff & commit | `docs/HANDOFF.md` updated, validator green, committed on `main` | **PASS** | Static validator green; verified changes committed locally on `main` (`git push origin main` left for user credentials). |

> **Known runtime caveat (intermittent on 4-vCPU VM with Fast-DDS):** In some launches with `slam_toolbox` active, `controller_server`'s `tf_help` reports `Transform data too old when converting from map to odom` (frozen at an early timestamp even though `/bot_1/tf` itself is publishing live at ~20–50 Hz and `planner_server`/`bt_navigator` see fresh transforms), causing `controller_server` to abort immediately as `Reached the goal!` with `path_len=0.000m`. Launching with `slam:=false` + static `map → odom` (or re-launching) avoids it; switching to CycloneDDS (`ros-humble-rmw-cyclonedds-cpp`, `export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`) is recommended for multi-node/multi-host deployments per Nav2 Humble docs.

### Verified launch & inspection commands

```bash
source /opt/ros/humble/setup.bash
cd ~/semantic_amr_ws
colcon build --symlink-install
source install/setup.bash

# Full simulation (Gazebo + RViz2 + SLAM + perception + Nav2 + fault_monitor)
ros2 launch mini_bot_bringup sim.launch.py use_sim:=true

# Headless simulation (lower CPU load in VM)
ros2 launch mini_bot_bringup sim.launch.py use_sim:=true gui:=false rviz:=false

# Test semantic lookup and semantic goal resolution
ros2 service call /bot_1/get_semantic_object mini_bot_interfaces/srv/GetSemanticObject "{label: 'chair', min_confidence: 0.3}"
ros2 action send_goal /bot_1/resolve_semantic_goal mini_bot_interfaces/action/ResolveSemanticGoal "{query: 'go to the bottle', label: 'bottle', min_confidence: 0.3, nearest_to_robot: true}" --feedback

# Check lifecycle states & controllers
ros2 lifecycle get /bot_1/fault_monitor
ros2 control list_controllers -c /bot_1/controller_manager

# Extract metrics from recorded bags
python3 scripts/extract_metrics.py --experiment fault_ablation --bag ~/semantic_amr_ws/bags/bt_recovery_box_run --config with_bt_recovery_box --fault-start 8.0 --fault-end 40.0 --out-dir ~/semantic_amr_ws/metrics_output/bt_recovery_box
python3 scripts/extract_metrics.py --experiment fault_ablation --bag ~/semantic_amr_ws/fault_bags/fault_20261223_200312 --config with_lifecycle_scan_timeout --fault-start 0.5 --fault-end 4.5 --out-dir ~/semantic_amr_ws/metrics_output/scan_timeout
python3 scripts/extract_metrics.py --experiment sim_to_real --bag ~/semantic_amr_ws/bags/sim_semantic_nav_run --config sim_humble --goal-x 0.45 --goal-y 0.09 --out-dir ~/semantic_amr_ws/metrics_output/sim_semantic_nav
```

### Verified TF chain & canonical topics/actions

- **TF tree (on `/bot_1/tf` and `/bot_1/tf_static`, no global `/tf`):**
  `map → odom → base_footprint → base_link → {laser_frame, imu_link, camera_link → camera_optical_frame, left_wheel_link, right_wheel_link, caster_link, front_caster_link}`
- **Topics verified active:**
  `/bot_1/scan`, `/bot_1/odom`, `/bot_1/imu`, `/bot_1/camera/image_raw`, `/bot_1/camera/camera_info`,
  `/bot_1/cmd_vel`, `/bot_1/diff_drive_controller/cmd_vel_unstamped`, `/bot_1/joint_states`,
  `/bot_1/map`, `/bot_1/map_metadata`, `/bot_1/map_updates`, `/bot_1/plan`,
  `/bot_1/global_costmap/costmap`, `/bot_1/local_costmap/costmap`,
  `/bot_1/semantic_map`, `/bot_1/fault_monitor/status`, `/bot_1/tf`, `/bot_1/tf_static`, `/clock`.
- **Actions & services verified:**
  `/bot_1/resolve_semantic_goal`, `/bot_1/navigate_to_pose`, `/bot_1/navigate_through_poses`,
  `/bot_1/compute_path_to_pose`, `/bot_1/follow_path`, `/bot_1/spin`, `/bot_1/backup`, `/bot_1/wait`,
  `/bot_1/drive_on_heading`, `/bot_1/assisted_teleop`, `/bot_1/get_semantic_object`.

### Fixes applied during live verification

1. `src/mini_bot_bt/src/fault_monitor_node.cpp` — replaced 5 invalid `SteadyTime::now()` calls with `std::chrono::steady_clock::now()`.
2. `src/mini_bot_interfaces/CMakeLists.txt` — added `find_package()` calls for `action_msgs`, `builtin_interfaces`, `geometry_msgs`, `std_msgs`.
3. `src/mini_bot_perception/package.xml`, `src/mini_bot_nav/package.xml`, `src/mini_bot_slam/package.xml` — removed invalid `<buildtool_depend>ament_python</buildtool_depend>`.
4. `src/mini_bot_nav/package.xml`, `src/mini_bot_bringup/package.xml` — added runtime `<exec_depend>` entries for `nav2_dwb_controller` and `nav2_navfn_planner`.
5. `src/mini_bot_control/scripts/odom_tf_broadcaster.py`, `scripts/extract_metrics.py`, `scripts/validate_workspace.py` — added executable (`+x`) permissions.
6. `src/mini_bot_bringup/rviz/view_bot.rviz` — added Camera (`rviz_default_plugins/Image`) display on `/bot_1/camera/image_raw`.
7. `src/mini_bot_bringup/launch/sim.launch.py` — stripped XML comments from `robot_description` to work around Humble's `gazebo_ros2_control` `rcl/arguments.c:343` parameter parse crash; remapped `slam_toolbox` `/map` and `/map_metadata` into `/bot_1` (also remapped in `real.launch.py`).
8. `src/mini_bot_description/urdf/gazebo_plugins.xacro` — added `<frame_name>imu_link</frame_name>` so Gazebo does not lump IMU messages to `base_footprint`.
9. `src/mini_bot_description/urdf/mini_bot.urdf.xacro` — added symmetric low-friction `front_caster_link` (`x = +0.09`) so the chassis sits level (`pitch = 0.00°` instead of tipping `21.3°` nose-down into the floor).
10. `src/mini_bot_nav/config/nav2_params.yaml` & `src/mini_bot_slam/config/slam_toolbox_online_async.yaml` — lowered `controller_frequency` to `10.0` Hz, raised `transform_tolerance` / `transform_timeout` to `0.5` s, and set `transform_publish_period` to `0.05` s (20 Hz).
11. `scripts/validate_workspace.py` — ignored `build/`, `install/`, `log/`, `bags/`, `fault_bags/`, `metrics_output/`, and `semantic_map.json`; updated expected URDF frames/joints for `front_caster_link`/`front_caster_joint` and allowed `slam_toolbox` `TF_REMAPPINGS + [...]`.

### Sample bags & metrics paths (local, gitignored)

- `~/semantic_amr_ws/bags/sim_semantic_nav_run/` → `~/semantic_amr_ws/metrics_output/sim_semantic_nav/{per_run.csv,summary.csv,summary.md}`
- `~/semantic_amr_ws/bags/bt_recovery_box_run/` → `~/semantic_amr_ws/metrics_output/bt_recovery_box/{per_run.csv,summary.csv,summary.md}`
- `~/semantic_amr_ws/fault_bags/fault_20261223_200312/` → `~/semantic_amr_ws/metrics_output/scan_timeout/{per_run.csv,summary.csv,summary.md}`
- `~/semantic_amr_ws/semantic_map.json`

### Remaining hardware-only steps

- Flash, wire, and calibrate ESP32 micro-ROS firmware (`firmware/esp32_micro_ros/main.cpp` `TODO(hw)` items: encoder sign, deadband, PI gains, MPU6050 offsets, Wi-Fi/UDP agent IP, `2112` counts/rev, `0.21` m track width).
- Connect physical 2D LiDAR and camera, launch `ros2 launch mini_bot_bringup real.launch.py micro_ros_agent:=true micro_ros_transport:=udp4`.
- Install `ultralytics` + `yolov8n.pt` (optional GPU/host) to switch `semantic_mapper` from `mock` to `yolov8`.
- Add `/ground_truth/odom` (`libgazebo_ros_p3d.so`) and run full multi-trial Experiments 1–3 for `docs/PAPER_OUTLINE.md`.

---

## 13. 3-tier waffle-plate CAD, Gazebo meshes & `/ground_truth/odom` upgrade

Generated in one pass with FreeCAD 26.3 (`cad/scripts/build_waffle_amr.py`) and integrated
into `mini_bot_description` + `gazebo_plugins.xacro`:

- **CAD package (`cad/`):**
  - `cad/parts/*.FCStd` (20 parametric parts)
  - `cad/mini_bot_assembly.FCStd`, `cad/mini_bot_assembly.step` (45,444 entities)
  - `cad/meshes/*.stl` (18/18 binary, watertight `solid=True`, meters 1:1)
  - `cad/renders/mini_bot_{isometric,side,exploded}.png`
  - `cad/verification/geometry_report.json`, `cad/CAD_MANIFEST.md`
- **Geometry checks:** `all_solids_valid=True`, `ground_contacts_mm=0.000` on all 4 contacts
  (left/right wheels & symmetric front/rear low-profile recessed `Ø12 mm` ball transfer casters,
  `R = 0.006 m`, `z = -0.069 m`, peeking `4.0 mm` below tapered flanged steel cups tucked flat
  against `plate_lower` — replacing the earlier oversized `Ø40 mm` ball casters),
  `overlaps_mm3={}`, clear 360° LiDAR scan plane at `Z = 166 mm` (`lidar_blockers=[]`).
- **Integrated ROS 2 link meshes (copied from `cad/meshes/`):**
- `src/mini_bot_description/meshes/base_link_battery.stl`
- `src/mini_bot_description/meshes/base_link_led_green.stl`
- `src/mini_bot_description/meshes/base_link_led_red.stl`
- `src/mini_bot_description/meshes/base_link_metal.stl`
- `src/mini_bot_description/meshes/base_link_pcb_black.stl`
- `src/mini_bot_description/meshes/base_link_pcb_red.stl`
- `src/mini_bot_description/meshes/base_link_plates.stl`
- `src/mini_bot_description/meshes/camera.stl`
- `src/mini_bot_description/meshes/camera_visor.stl`
- `src/mini_bot_description/meshes/caster.stl`
- `src/mini_bot_description/meshes/front_caster.stl`
- `src/mini_bot_description/meshes/imu.stl`
- `src/mini_bot_description/meshes/left_wheel.stl`
- `src/mini_bot_description/meshes/left_wheel_hub.stl`
- `src/mini_bot_description/meshes/lidar.stl`
- `src/mini_bot_description/meshes/lidar_band.stl`
- `src/mini_bot_description/meshes/right_wheel.stl`
- `src/mini_bot_description/meshes/right_wheel_hub.stl`
- **Ground-truth odometry (`TODO(AGY-07)`):** `libgazebo_ros_p3d.so` added to
  `src/mini_bot_description/urdf/gazebo_plugins.xacro` publishing `/ground_truth/odom`
  (`world → base_footprint`, 50 Hz) for Experiment 1 drift benchmarking.
- **Ubuntu sync after pulling this update:**
  ```bash
  cd ~/semantic_amr_ws && git pull origin main && colcon build --symlink-install --packages-select mini_bot_description
  ```
- **CycloneDDS (eliminates intermittent Fast-DDS `tf_help` stall):**
  ```bash
  sudo apt install -y ros-humble-rmw-cyclonedds-cpp
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  ```

### Upgrade PASS / FAIL table

| Check | Result | Detail |
| --- | --- | --- |
| FreeCAD 3-tier waffle AMR build | **PASS** | 20 parts, assembly FCStd, STEP (45,444 ents), 3 PNG renders, `CAD_MANIFEST.md`. |
| CAD geometry checks | **PASS** | `all_solids_valid=True`, `ground=0.000 mm`, `overlaps={}`, `lidar_blockers=[]`. |
| Binary STL exports (meters 1:1) | **PASS** | 18/18 watertight solid STLs installed under `src/mini_bot_description/meshes/`. |
| `colcon build` (3 pkgs) + `check_urdf` | **PASS** | `mini_bot_description`, `mini_bot_perception`, `mini_bot_bringup` built in 12.8 s; URDF valid. |
| Gazebo mesh spawn & sensor smoke check | **PASS** | Clean spawn (0 mesh errors), IMU `imu_link` `rpy=(-0.00, 0.00, -0.00) deg`, LiDAR `360/360` finite (`0.89–3.89 m`). |
| `/ground_truth/odom` (`gazebo_ros_p3d`) | **PASS** | 167 msgs (`frame='world'`, `child='base_footprint'`, `xyz=(0.000,0.000,-0.000)`). |
