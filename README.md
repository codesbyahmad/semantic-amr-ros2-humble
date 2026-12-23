# semantic-amr-ros2-humble

**A Fault-Tolerant, Sim-to-Real Semantic SLAM and Navigation Stack on ROS 2 Humble**

Final Year Project (FYP) workspace for a differential-drive Autonomous Mobile Robot
(`mini_bot`) that runs the **same** ROS 2 Humble upper stack in Gazebo Classic 11
simulation and on a real ESP32 micro-ROS robot:

- **Perception / semantic mapping** — YOLOv8 (+ deterministic mock fallback) → ground-plane
  projection → `mini_bot_interfaces/msg/SemanticMap` on `/bot_1/semantic_map`, exported
  atomically to `semantic_map.json`.
- **Localisation & mapping** — SLAM Toolbox (online async) → `/bot_1/map` and TF `map -> odom`.
- **Navigation** — Nav2 (controller_server, planner_server, behavior_server, bt_navigator,
  lifecycle_manager) with DWB + NavFn and a custom BehaviorTree.CPP tree
  (`explore_and_recover.xml`).
- **Semantic goals** — `resolve_semantic_goal` action server turns "go to the red crate"
  into a collision-free Nav2 `NavigateToPose` goal via `/bot_1/resolve_semantic_goal`.
- **Fault tolerance** — `fault_monitor` `rclcpp_lifecycle::LifecycleNode` watchdog on
  `/bot_1/scan` and `/bot_1/odom`, transient-local status on `/bot_1/fault_monitor/status`,
  and automatic `rosbag2` capture of fault windows.
- **Embedded** — ESP32 micro-ROS firmware stub (Wi-Fi UDP or serial transport) publishing
  `/bot_1/odom`, `/bot_1/imu`, `/bot_1/joint_states` and subscribing `/bot_1/cmd_vel`.
- **Offline analytics** — stdlib-only `scripts/extract_metrics.py` converts bags/CSVs into
  paper-ready tables for the three evaluation experiments.

> **Status:** complete scaffold, statically validated (`python scripts/validate_workspace.py`,
> 973/973 checks before docs). It has **not yet been compiled or launched on a ROS 2 host** —
> see [docs/HANDOFF.md](docs/HANDOFF.md) for the exact Ubuntu 22.04 build/run steps and TODOs.

## Team

| Name | SAP ID | Role |
|---|---|---|
| Ahmad Sheraz | 70177829 | Group Leader — ROS 2 Architecture & Integration |
| Ahetsam Umer | 70177744 | Perception (YOLOv8), Semantic Mapping & Benchmarking |
| Wassam Zaid | 70177917 | Embedded micro-ROS (ESP32), Sensors & Hardware Bringup |

**Program:** BS Robotics & Artificial Intelligence (BSRAI), Section B,
The University of Lahore (UOL).

## Target platform

| Component | Version / choice |
|---|---|
| OS | Ubuntu 22.04 LTS (Jammy) |
| ROS 2 | Humble Hawksbill |
| Simulator | Gazebo Classic 11 + `gazebo_ros2_control` + `ros2_control` |
| Controllers | `joint_state_broadcaster`, `diff_drive_controller` |
| SLAM | `slam_toolbox` (online async) |
| Navigation | `nav2_bringup` servers, NavFn planner, DWB controller |
| Behaviour trees | `BehaviorTree.CPP` v3 (Nav2 Humble BT nodes) |
| Perception | `ultralytics` YOLOv8 (optional at runtime, mock fallback built in) |
| Embedded | ESP32 + micro-ROS (`micro_ros_arduino`, `humble`) |
| Robot namespace | `/bot_1` (TF isolated on `/bot_1/tf` and `/bot_1/tf_static`) |

Only ROS 2 Humble / Ubuntu 22.04 compatible APIs are used (no Iron/Jazzy-only APIs).

## Repository layout

```text
semantic-amr-ros2-humble/
├── README.md                  ← this file
├── .gitignore
├── docs/
│   ├── PROPOSAL.md            ← FYP proposal (scope, architecture, BOM & budget in PKR, timeline)
│   ├── PAPER_OUTLINE.md       ← IEEE two-column conference paper outline (LaTeX-ready)
│   ├── TEAM_ROLES.md          ← ownership matrix + Git branch conventions
│   └── HANDOFF.md             ← every file, install/build/run commands, TODO(AGY) for Antigravity
├── firmware/
│   └── esp32_micro_ros/       ← ESP32 micro-ROS firmware stub (main.cpp + README.md)
├── scripts/
│   ├── extract_metrics.py     ← stdlib-only bag/CSV → paper metrics tables
│   └── validate_workspace.py  ← static validation (XML/Xacro/YAML/AST/topology/docs)
└── src/                       ← 8 ROS 2 packages
    ├── mini_bot_interfaces/   ← ament_cmake: SemanticObject, SemanticMap, GetSemanticObject, ResolveSemanticGoal
    ├── mini_bot_description/  ← ament_cmake: URDF/Xacro, gazebo_plugins.xacro, ros2_control.xacro
    ├── mini_bot_control/      ← ament_cmake: diff_drive_controller.yaml, control.launch.py, odom_tf_broadcaster.py
    ├── mini_bot_slam/         ← ament_python: slam_toolbox_online_async.yaml, frontier_explorer
    ├── mini_bot_perception/   ← ament_python: semantic_mapper (YOLOv8 + mock fallback)
    ├── mini_bot_nav/          ← ament_python: nav2_params.yaml, semantic_goal_server
    ├── mini_bot_bt/           ← ament_cmake: fault_monitor_node (C++ lifecycle), explore_and_recover.xml
    └── mini_bot_bringup/      ← ament_cmake: sim.launch.py, real.launch.py, arena.world, view_bot.rviz
```

## Topic & TF contract (namespace `/bot_1`)

| Interface | Name | Type |
|---|---|---|
| Topic | `/bot_1/scan` | `sensor_msgs/msg/LaserScan` |
| Topic | `/bot_1/odom` | `nav_msgs/msg/Odometry` |
| Topic | `/bot_1/imu` | `sensor_msgs/msg/Imu` |
| Topic | `/bot_1/cmd_vel` | `geometry_msgs/msg/Twist` |
| Topic | `/bot_1/camera/image_raw` | `sensor_msgs/msg/Image` |
| Topic | `/bot_1/camera/camera_info` | `sensor_msgs/msg/CameraInfo` |
| Topic | `/bot_1/joint_states` | `sensor_msgs/msg/JointState` |
| Topic | `/bot_1/map` | `nav_msgs/msg/OccupancyGrid` |
| Topic | `/bot_1/plan` | `nav_msgs/msg/Path` |
| Topic | `/bot_1/semantic_map` | `mini_bot_interfaces/msg/SemanticMap` (transient local) |
| Topic | `/bot_1/fault_monitor/status` | `std_msgs/msg/String` JSON (transient local) |
| Topic | `/bot_1/robot_description` | `std_msgs/msg/String` |
| TF | `/bot_1/tf`, `/bot_1/tf_static` | remapped from `/tf`, `/tf_static` on every TF node |
| Service | `/bot_1/get_semantic_object` | `mini_bot_interfaces/srv/GetSemanticObject` |
| Action | `/bot_1/resolve_semantic_goal` | `mini_bot_interfaces/action/ResolveSemanticGoal` |
| Action | `/bot_1/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` (Nav2) |

Frame tree: `map → odom → base_footprint → base_link → {left_wheel_link, right_wheel_link,
caster_link, imu_link, laser_frame, camera_link → camera_optical_frame}`.
Driven joints: `left_wheel_joint`, `right_wheel_joint` (radius 0.04 m, separation 0.21 m).

## Quick start (Ubuntu 22.04 + ROS 2 Humble)

```bash
# 1. Source ROS 2 Humble
source /opt/ros/humble/setup.bash

# 2. Install dependencies (see docs/HANDOFF.md for the apt package list)
rosdep install --from-paths src --ignore-src -r -y

# 3. Build
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

# 4. Simulation (Gazebo Classic 11 + full stack + RViz2)
ros2 launch mini_bot_bringup sim.launch.py
ros2 launch mini_bot_bringup sim.launch.py gui:=false rviz:=false explore:=true

# 5. Real robot (ESP32 micro-ROS; add micro_ros_agent:=true to start the agent)
ros2 launch mini_bot_bringup real.launch.py
ros2 launch mini_bot_bringup real.launch.py micro_ros_agent:=true \
    micro_ros_transport:=udp4 micro_ros_port:=8888
```

Send a semantic goal once the stack is up:

```bash
ros2 action send_goal /bot_1/resolve_semantic_goal \
  mini_bot_interfaces/action/ResolveSemanticGoal "{query: 'red crate'}"
```

## Metrics & validation (no ROS 2 needed for the validator)

```bash
# Static validation of XML/Xacro/YAML/Python/launch/BT/firmware/docs
python3 scripts/validate_workspace.py          # add -v for every check

# Extract paper metrics from rosbag2 (sqlite3 .db3) and CSV logs
python3 scripts/extract_metrics.py --experiment sim_to_real \
    --manifest metrics/sim_to_real.csv --out-dir metrics_output
python3 scripts/extract_metrics.py --experiment fault_ablation \
    --manifest metrics/fault_ablation.csv --out-dir metrics_output
python3 scripts/extract_metrics.py --experiment embedded_profile \
    --csv metrics/embedded_*.csv --out-dir metrics_output
```

## Documentation

- [docs/PROPOSAL.md](docs/PROPOSAL.md) — title, team roster, abstract, problem statement,
  objectives, scope, architecture diagram, methodology, hardware BOM & budget in PKR,
  risk mitigation, 20–24 week timeline.
- [docs/PAPER_OUTLINE.md](docs/PAPER_OUTLINE.md) — IEEE two-column conference paper outline
  with the three experiments (sim-to-real parity, fault-recovery ablation, embedded profiling).
- [docs/TEAM_ROLES.md](docs/TEAM_ROLES.md) — module ownership table and Git branch conventions.
- [docs/HANDOFF.md](docs/HANDOFF.md) — complete file inventory, install/build/launch commands,
  and TODOs for Antigravity (AGY).

## Git

- Default branch: `main`
- Remote: `origin` → `https://github.com/codesbyahmad/semantic-amr-ros2-humble.git`
- Branches: `main`, `feat/sim`, `feat/perception`, `feat/firmware` (see `docs/TEAM_ROLES.md`)

## License

Apache-2.0 (see each `package.xml`).
