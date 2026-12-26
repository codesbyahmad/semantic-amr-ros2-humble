# semantic-amr-ros2-humble

**A Fault-Tolerant, Sim-to-Real Semantic SLAM and Navigation Stack on ROS 2 Humble**

Final Year Project (FYP) workspace for a 3-tier matte-black waffle-plate differential-drive
Autonomous Mobile Robot (`mini_bot`, symmetric low-profile recessed `Ø12 mm` ball transfer
casters) running the **same** ROS 2 Humble upper stack in Gazebo Classic 11 simulation and
on an ESP32 micro-ROS robot:

- **Perception / semantic mapping** — YOLOv8 (+ deterministic mock fallback) → ground-plane
  projection → `mini_bot_interfaces/msg/SemanticMap` on `/bot_1/semantic_map`, exported
  atomically to `semantic_map.json`.
- **Localisation & mapping** — SLAM Toolbox (online async) → `/bot_1/map` and TF `map -> odom`.
- **Navigation** — Nav2 (`controller_server`, `planner_server`, `behavior_server`,
  `bt_navigator`, `lifecycle_manager`) with DWB + NavFn and a custom BehaviorTree.CPP tree
  (`explore_and_recover.xml`).
- **Semantic goals** — `resolve_semantic_goal` action server turns "go to the bottle" into a
  collision-free Nav2 `NavigateToPose` goal via `/bot_1/resolve_semantic_goal`.
- **Fault tolerance** — `fault_monitor` `rclcpp_lifecycle::LifecycleNode` watchdog on
  `/bot_1/scan` and `/bot_1/odom`, transient-local status on `/bot_1/fault_monitor/status`,
  and automatic `rosbag2` capture of fault windows.
- **Ground truth** — `gazebo_ros_p3d` publishes `/ground_truth/odom` (`world -> base_footprint`)
  for Experiment 1 odometry drift evaluation.
- **CAD & meshes** — Parametric FreeCAD 26.3 3-tier waffle-plate assembly (`cad/`) with 18
  watertight binary STL meshes (meters 1:1) integrated into `src/mini_bot_description/meshes/`.
- **Embedded** — ESP32 micro-ROS firmware stub (Wi-Fi UDP or serial transport) publishing
  `/bot_1/odom`, `/bot_1/imu`, `/bot_1/joint_states` and subscribing `/bot_1/cmd_vel`.
- **Offline analytics** — stdlib-only `scripts/extract_metrics.py` converts bags/CSVs into
  paper-ready tables for the three evaluation experiments.

> **Status:** built and verified live on **Ubuntu 22.04.5 LTS + ROS 2 Humble + Gazebo Classic 11**
> (**8/8 packages** compiled with `colcon build --symlink-install`, static validator
> **1186/1186 PASS**, end-to-end `resolve_semantic_goal` → `bottle_1` verified with
> `STATUS_SUCCEEDED` and **0.584 m** path length, fault-monitor `rosbag2` capture & BT `Spin`
> recovery verified). Hardware-only ESP32/LiDAR calibration steps remain — see
> [docs/HANDOFF.md](docs/HANDOFF.md).

## Downloads & Proposal PDF

- **Latest Release (`v1.0.3`) — Full Setup Archive:**
  [GitHub Release v1.0.3](https://github.com/codesbyahmad/semantic-amr-ros2-humble/releases/tag/v1.0.3)
  (includes `semantic-amr-ros2-humble-v1.0.3.tar.gz`, SHA-256 checksum, and `PROPOSAL.pdf`)
- **FYP Proposal (PDF):** [docs/PROPOSAL.pdf](docs/PROPOSAL.pdf) *(7-page formatted PDF with embedded 3-tier CAD renders, architecture diagram, PKR BOM, risk matrix, timeline, and verified status)*
- **Shortcuts Cheat Sheet (PDF):** [docs/SHORTCUTS_CHEATSHEET.pdf](docs/SHORTCUTS_CHEATSHEET.pdf) *(1-page printable desk card: Ubuntu/Windows shortcuts, teleop keypad, semantic goals, topics & troubleshooting)*
- **Step-by-step Setup Guide:** [SETUP.md](SETUP.md)
- **CAD Manifest & Renders:** [cad/CAD_MANIFEST.md](cad/CAD_MANIFEST.md)

## Team

| Name | SAP ID | Role |
|---|---|---|
| Ahmad Sheraz | 70177829 | Group Leader — ROS 2 Architecture & Integration |
| Ahetsam Umer | 70177744 | Perception (YOLOv8), Semantic Mapping & Benchmarking |
| Wassam Zaid | 70177917 | Embedded micro-ROS (ESP32), Sensors & Hardware Bringup |

**Program:** BS Robotics & Artificial Intelligence (BSRAI), 5th Semester, Section B,
The University of Lahore (UOL).

## Target platform

| Component | Version / choice |
|---|---|
| OS | Ubuntu 22.04 LTS (Jammy) |
| ROS 2 | Humble Hawksbill |
| RMW middleware | **CycloneDDS** (`rmw_cyclonedds_cpp`, avoids Fast-DDS `tf_help` stalls) |
| Simulator | Gazebo Classic 11 + `gazebo_ros2_control` + `ros2_control` + `gazebo_ros_p3d` |
| Controllers | `joint_state_broadcaster`, `diff_drive_controller` |
| SLAM | `slam_toolbox` (online async, remapped to `/bot_1/map`) |
| Navigation | Nav2 servers, NavFn planner, DWB controller |
| Behaviour trees | `BehaviorTree.CPP` v3 (Nav2 Humble BT nodes) |
| Perception | `ultralytics` YOLOv8 (optional at runtime, mock fallback built in) |
| Embedded | ESP32 + micro-ROS (`micro_ros_arduino`, `humble`) |
| Robot namespace | `/bot_1` (TF isolated on `/bot_1/tf` and `/bot_1/tf_static`) |

Only ROS 2 Humble / Ubuntu 22.04 compatible APIs are used (no Iron/Jazzy-only APIs).

## Repository layout

```text
semantic-amr-ros2-humble/
├── README.md                  ← this file
├── SETUP.md                   ← isolated Ubuntu 22.04 + CycloneDDS setup guide
├── .gitignore
├── cad/                       ← FreeCAD 26.3 3-tier waffle-plate CAD, STEP, STLs, renders, CAD_MANIFEST.md
├── docs/
│   ├── PROPOSAL.pdf           ← formatted 7-page FYP Proposal PDF (with CAD renders)
│   ├── SHORTCUTS_CHEATSHEET.pdf ← 1-page printable Quick-Mode Shortcuts & driving desk card
│   ├── PROPOSAL.md            ← FYP proposal source
│   ├── PAPER_OUTLINE.md       ← IEEE two-column conference paper outline (LaTeX-ready)
│   ├── TEAM_ROLES.md          ← ownership matrix + Git branch conventions
│   └── HANDOFF.md             ← complete inventory, verified commands, PASS/FAIL tables, TODO(AGY)
├── firmware/
│   └── esp32_micro_ros/       ← ESP32 micro-ROS firmware stub (main.cpp + README.md)
├── scripts/
│   ├── setup_workspace.sh     ← one-command isolated Ubuntu 22.04 + CycloneDDS installer/builder
│   ├── env_shortcuts.sh       ← sourceable quick-mode launchers (sim_up, gz_sim, rviz_up, go_to, ...)
│   ├── {sim_up,gz_sim,sim_headless,rviz_up,go_to,sim_kill,ws_build,open_cad}.sh ← standalone wrappers
│   ├── windows_shortcuts.ps1  ← PowerShell quick-mode helpers (FreeCAD, PDF, repo, VM SSH shortcuts)
│   ├── open_cad.bat           ← double-click Windows FreeCAD launcher
│   ├── extract_metrics.py     ← stdlib-only bag/CSV → paper metrics tables
│   └── validate_workspace.py  ← static validation (XML/Xacro/YAML/AST/topology/docs)
└── src/                       ← 8 ROS 2 packages
    ├── mini_bot_interfaces/   ← ament_cmake: SemanticObject, SemanticMap, GetSemanticObject, ResolveSemanticGoal
    ├── mini_bot_description/  ← ament_cmake: URDF/Xacro, 18 STL meshes, gazebo_plugins.xacro (incl. p3d), ros2_control.xacro
    ├── mini_bot_control/      ← ament_cmake: diff_drive_controller.yaml, control.launch.py, odom_tf_broadcaster.py
    ├── mini_bot_slam/         ← ament_python: slam_toolbox_online_async.yaml, frontier_explorer
    ├── mini_bot_perception/   ← ament_python: semantic_mapper (YOLOv8 + mock fallback)
    ├── mini_bot_nav/          ← ament_python: nav2_params.yaml, semantic_goal_server
    ├── mini_bot_bt/           ← ament_cmake: explore_and_recover.xml, fault_monitor_node (lifecycle + rosbag2)
    └── mini_bot_bringup/      ← ament_cmake: sim.launch.py, real.launch.py, arena.world, view_bot.rviz
```

## Topic, service & action contract

| Kind | Name | Type |
|---|---|---|
| Topic | `/bot_1/scan` | `sensor_msgs/msg/LaserScan` (`laser_frame`) |
| Topic | `/bot_1/odom` | `nav_msgs/msg/Odometry` (`odom -> base_footprint`) |
| Topic | `/ground_truth/odom` | `nav_msgs/msg/Odometry` (`world -> base_footprint`, `gazebo_ros_p3d`) |
| Topic | `/bot_1/imu` | `sensor_msgs/msg/Imu` (`imu_link`) |
| Topic | `/bot_1/cmd_vel` | `geometry_msgs/msg/Twist` |
| Topic | `/bot_1/camera/image_raw` | `sensor_msgs/msg/Image` (`camera_optical_frame`) |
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
caster_link, front_caster_link, imu_link, laser_frame, camera_link → camera_optical_frame}`.
Driven joints: `left_wheel_joint`, `right_wheel_joint` (radius 0.04 m, separation 0.21 m).

## Full setup flow (Ubuntu 22.04 + ROS 2 Humble + CycloneDDS)

### Option 1 — Download release archive + automated script (recommended)

```bash
mkdir -p ~/semantic_amr_ws
tar -xzf semantic-amr-ros2-humble-v1.0.3.tar.gz -C ~/semantic_amr_ws
cd ~/semantic_amr_ws
./scripts/setup_workspace.sh
```

### Option 2 — Clone & isolated manual build

```bash
git clone https://github.com/codesbyahmad/semantic-amr-ros2-humble.git ~/semantic_amr_ws
cd ~/semantic_amr_ws

# Isolated ROS 2 Humble sourcing (prevents leakage from other workspaces)
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH
source /opt/ros/humble/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

# Simulation (Gazebo Classic 11 + full stack + RViz2)
ros2 launch mini_bot_bringup sim.launch.py use_sim:=true
ros2 launch mini_bot_bringup sim.launch.py use_sim:=true gui:=false rviz:=false

# Real robot (ESP32 micro-ROS; add micro_ros_agent:=true to start the agent)
ros2 launch mini_bot_bringup real.launch.py micro_ros_agent:=true \
    micro_ros_transport:=udp4 micro_ros_port:=8888
```

Send a semantic goal once the stack is up:

```bash
ros2 action send_goal /bot_1/resolve_semantic_goal \
  mini_bot_interfaces/action/ResolveSemanticGoal \
  "{query: 'go to the bottle', label: 'bottle', min_confidence: 0.3, nearest_to_robot: true}" \
  --feedback
```

## Quick-Mode Shortcuts & One-Command Launchers

Source once per shell (or add to `~/.bashrc` on Ubuntu):

```bash
echo 'source ~/semantic_amr_ws/scripts/env_shortcuts.sh' >> ~/.bashrc
source ~/.bashrc
```

Every launcher automatically unsets `AMENT_PREFIX_PATH`, `CMAKE_PREFIX_PATH`,
`COLCON_PREFIX_PATH`, and `PYTHONPATH`, sources `/opt/ros/humble/setup.bash` +
`install/setup.bash`, and exports `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`.
Standalone wrappers (`./scripts/<name>.sh`) also work without modifying `~/.bashrc`.

| Shortcut | Ubuntu (`source scripts/env_shortcuts.sh` or `./scripts/<name>.sh`) | Windows (`scripts\windows_shortcuts.ps1`) | What it does |
|---|---|---|---|
| `sim_up` | `sim_up [args]` | `sim_up [args]` *(via VM)* | Full stack: Gazebo GUI + RViz2 + SLAM + Nav2 + perception + `fault_monitor` |
| `gz_sim` | `gz_sim [args]` | `gz_sim [args]` *(via VM)* | Gazebo Classic GUI + robot spawn + `ros2_control` only |
| `sim_headless` | `sim_headless [args]` | `sim_headless [args]` *(via VM)* | Full stack headless (`gui:=false rviz:=false`, lower CPU) |
| `rviz_up` | `rviz_up [real]` | `rviz_up [real]` *(via VM)* | RViz2 with `view_bot.rviz` & `/bot_1` TF remaps (`real` sets `use_sim_time:=false`) |
| `go_to` | `go_to "bottle" [conf]` | `go_to "bottle" [conf]` *(via VM)* | Sends `ResolveSemanticGoal` (default `min_confidence: 0.3`, `--feedback`) |
| `sim_kill` | `sim_kill` | `sim_kill` *(via VM)* | Cleanly terminates stray Gazebo, RViz2, Nav2, SLAM & ROS 2 processes + daemon |
| `ws_build` | `ws_build [pkg...]` | `ws_build [pkg...]` *(via VM)* | Isolated `colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release` |
| `open_cad` | `open_cad [file]` | `open_cad [file]` or `scripts\open_cad.bat` | Opens `cad/mini_bot_assembly.FCStd` (or latest `.FCStd`) in FreeCAD |
| `amr_env` | `amr_env` | — | Resets env vars, sources Humble + workspace, sets CycloneDDS |
| `open_proposal` / `open_repo` | — | `open_proposal` / `open_repo` | Opens `docs\PROPOSAL.pdf` or repo folder in Explorer |
| `vm_ssh` / `vm_cmd` / `sync_repo` | — | `vm_ssh`, `vm_cmd "<sh>"`, `sync_repo [-IncludeVm]` | SSH/command helper for Ubuntu VM (set `$env:SEMANTIC_AMR_VM = "user@<vm-ip>"`) |

PowerShell tip: dot-source `. .\scripts\windows_shortcuts.ps1` once per terminal (or run
`.\scripts\windows_shortcuts.ps1 open_cad` directly). Run `amr_help` to print this table anytime.

## Metrics & validation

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

- [docs/PROPOSAL.pdf](docs/PROPOSAL.pdf) — formatted 7-page FYP proposal PDF (primary deliverable).
- [docs/PROPOSAL.md](docs/PROPOSAL.md) — editable proposal source.
- [SETUP.md](SETUP.md) — complete Ubuntu 22.04 + CycloneDDS setup & troubleshooting guide.
- [docs/PAPER_OUTLINE.md](docs/PAPER_OUTLINE.md) — IEEE two-column conference paper outline
  with the three experiments (sim-to-real parity, fault-recovery ablation, embedded profiling).
- [docs/TEAM_ROLES.md](docs/TEAM_ROLES.md) — module ownership table and Git branch conventions.
- [docs/HANDOFF.md](docs/HANDOFF.md) — complete file inventory, verified commands, PASS/FAIL
  tables, CAD/mesh integration summary, and remaining hardware-only TODOs.

## Git

- Default branch: `main`
- Remote: `origin` → `https://github.com/codesbyahmad/semantic-amr-ros2-humble.git`
- Branches: `main`, `feat/sim`, `feat/perception`, `feat/firmware` (see `docs/TEAM_ROLES.md`)

## License

Apache-2.0 (see each `package.xml`).
