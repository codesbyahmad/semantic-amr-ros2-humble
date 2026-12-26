# Team Roles & Module Ownership

**Project:** `semantic-amr-ros2-humble` — A Fault-Tolerant, Sim-to-Real Semantic SLAM and
Navigation Stack on ROS 2 Humble
**Program:** BS Robotics & Artificial Intelligence (BSRAI), 5th Semester, Section B, The University of Lahore (UOL)

## Team Roster

| Name | SAP ID | Role | Primary branch |
|---|---|---|---|
| Ahmad Sheraz | 70177829 | Group Leader — ROS 2 Architecture & Integration | `main`, `feat/sim` |
| Ahetsam Umer | 70177744 | Perception (YOLOv8), Semantic Mapping & Benchmarking | `feat/perception` |
| Wassam Zaid | 70177917 | Embedded micro-ROS (ESP32), Sensors & Hardware Bringup | `feat/firmware` |

Every member is responsible for reviewing at least one pull request from each other member,
for contributing to the paper (`docs/PAPER_OUTLINE.md`) and for keeping `docs/HANDOFF.md`
up to date whenever their module changes.

## Module Ownership Table

| Module / Path | Key files | Primary owner | Supporting | Branch |
|---|---|---|---|---|
| `src/mini_bot_interfaces` | `msg/SemanticObject.msg`, `msg/SemanticMap.msg`, `srv/GetSemanticObject.srv`, `action/ResolveSemanticGoal.action` | Ahmad Sheraz (ROS 2 Architecture) | Ahetsam, Wassam | `main` (changes by PR only) |
| `src/mini_bot_description` | `urdf/mini_bot.urdf.xacro`, `urdf/gazebo_plugins.xacro`, `urdf/ros2_control.xacro` | Ahmad Sheraz (ROS 2 Architecture) | Wassam (hardware dimensions) | `feat/sim` |
| `src/mini_bot_control` | `config/diff_drive_controller.yaml`, `launch/control.launch.py`, `scripts/odom_tf_broadcaster.py` | Ahmad Sheraz (ROS 2 Architecture) | Wassam (real `odom`/TF contract) | `feat/sim` |
| `src/mini_bot_bringup` | `launch/sim.launch.py`, `launch/real.launch.py`, `worlds/arena.world`, `rviz/view_bot.rviz` | Ahmad Sheraz (Integration) | Ahetsam, Wassam | `feat/sim` |
| `src/mini_bot_slam` | `config/slam_toolbox_online_async.yaml`, `mini_bot_slam/frontier_explorer.py` | Ahmad Sheraz (ROS 2 Architecture) | Ahetsam (semantic goals vs. frontier) | `feat/sim` |
| `src/mini_bot_perception` | `mini_bot_perception/semantic_mapper.py` | Ahetsam Umer (YOLOv8, Semantic Mapping) | Ahmad Sheraz (TF/projection review) | `feat/perception` |
| `src/mini_bot_nav` | `config/nav2_params.yaml`, `mini_bot_nav/semantic_goal_server.py` | Ahetsam Umer (Semantic Navigation) | Ahmad Sheraz (Nav2 tuning) | `feat/perception` |
| `src/mini_bot_bt` | `src/fault_monitor_node.cpp`, `behavior_trees/explore_and_recover.xml` | Ahmad Sheraz (ROS 2 Architecture) | Ahetsam Umer (ablation + fault bags) | `feat/sim` |
| `firmware/esp32_micro_ros` | `main.cpp`, `README.md` | Wassam Zaid (Embedded micro-ROS, Sensors, Hardware) | Ahmad Sheraz (topic/TF contract) | `feat/firmware` |
| `scripts/extract_metrics.py` | metrics extraction for Experiments A/B/C | Ahetsam Umer (Benchmarking) | Ahmad Sheraz (bag format review) | `feat/perception` |
| `scripts/validate_workspace.py` | static cross-file validation | Ahmad Sheraz | all (keep green) | `main` (changes by PR only) |
| `docs/PROPOSAL.md`, `docs/PAPER_OUTLINE.md` | proposal, paper outline | Ahmad Sheraz (lead) | Ahetsam (benchmarking sections), Wassam (hardware/firmware sections) | `main` (PR only) |
| `docs/TEAM_ROLES.md` | this file | Ahmad Sheraz | all | `main` (PR only) |
| `docs/HANDOFF.md` | file inventory, build/run commands, TODO(AGY) | Ahmad Sheraz | all | `main` (PR only) |
| `README.md`, `.gitignore` | workspace overview, ignore rules | Ahmad Sheraz | all | `main` (PR only) |

## Member Responsibilities

### Ahmad Sheraz — SAP ID 70177829 — Group Leader, ROS 2 Architecture & Integration
- Owns the overall architecture, namespace `/bot_1` and TF isolation (`/bot_1/tf`, `/bot_1/tf_static`).
- `mini_bot_interfaces`, `mini_bot_description`, `mini_bot_control`, `mini_bot_bringup`,
  `mini_bot_slam`, `mini_bot_bt` (fault monitor lifecycle node + BehaviorTree.CPP tree).
- Integration gatekeeper: only merges into `main` after `python3 scripts/validate_workspace.py`
  passes and `colcon build` is clean on the lab machine.
- Coordinates the 20–24 week timeline, risk register and viva/demo scheduling.

### Ahetsam Umer — SAP ID 70177744 — Perception (YOLOv8), Semantic Mapping & Benchmarking
- Owns `mini_bot_perception` (`semantic_mapper`: YOLOv8 detector + mock fallback, CameraInfo
  ground projection, TF `map <- camera_optical_frame`, merge radius, atomic JSON export,
  `get_semantic_object` service).
- Owns `mini_bot_nav` (`semantic_goal_server` action server, standoff pose selection,
  `nav2_params.yaml` semantics of goals).
- Owns benchmarking: experiment manifests, bag recording SOP, running
  `scripts/extract_metrics.py` for the Sim-to-Real parity benchmark, Fault-recovery ablation
  and Embedded/offload profiling; produces tables/plots and the Results sections of the paper.

### Wassam Zaid — SAP ID 70177917 — Embedded micro-ROS (ESP32), Sensors & Hardware Bringup
- Owns `firmware/esp32_micro_ros/main.cpp` and `README.md`: encoder ISRs, TB6612FNG motor
  control, MPU6050 IMU over I2C, micro-ROS session management, Wi-Fi and serial transports,
  `/bot_1/cmd_vel` subscriber, `/bot_1/odom`, `/bot_1/imu`, `/bot_1/joint_states` publishers.
- Owns hardware bring-up: BOM procurement, chassis assembly, wiring, power (2S 18650 + buck),
  calibration (counts per wheel revolution, track width, IMU orientation, linear/angular
  velocity verification), USB camera mounting and `real.launch.py` hardware validation.
- Owns Experiment C instrumentation on the ESP32 side (CPU %, free heap, RSSI, latency CSV).

## Shared Contract (do not break without PR to `main`)

- Namespace `/bot_1`; frames `map`, `odom`, `base_footprint`, `base_link`, `laser_frame`,
  `imu_link`, `camera_link`, `camera_optical_frame`; joints `left_wheel_joint`,
  `right_wheel_joint`.
- Topics: `/bot_1/scan`, `/bot_1/odom`, `/bot_1/imu`, `/bot_1/cmd_vel`,
  `/bot_1/camera/image_raw`, `/bot_1/camera/camera_info`, `/bot_1/joint_states`, `/bot_1/map`,
  `/bot_1/plan`, `/bot_1/semantic_map`, `/bot_1/fault_monitor/status`,
  `/bot_1/robot_description`, `/bot_1/tf`, `/bot_1/tf_static`.
- Interfaces: service `/bot_1/get_semantic_object`, actions `/bot_1/resolve_semantic_goal`
  and `/bot_1/navigate_to_pose`.
- Geometry: wheel radius 0.04 m, separation 0.21 m, `base_link` height 0.075 m.

Any contract change requires: (1) updating the interface/URDF, (2) updating both launch files
and firmware constants, (3) updating `scripts/validate_workspace.py`, (4) green validation run.

## Git Branch Conventions

| Branch | Purpose | Owner | Merges into |
|---|---|---|---|
| `main` | Always buildable, validated integration branch; protected (PR + validation required) | Ahmad Sheraz | — |
| `feat/sim` | Gazebo simulation, URDF/Xacro, controllers, SLAM, Nav2 config, BT tree, fault monitor, bringup | Ahmad Sheraz | `main` |
| `feat/perception` | `semantic_mapper`, `semantic_goal_server`, metrics extraction, experiment manifests, paper results | Ahetsam Umer | `main` |
| `feat/firmware` | ESP32 micro-ROS firmware, hardware bring-up docs, sensor calibration notes | Wassam Zaid | `main` |

### Branch workflow (Git)

1. Branch from an up-to-date `main`: `git switch main && git pull && git switch feat/<area>`.
2. Keep commits small and scoped; use Conventional Commit prefixes:
   `feat(sim): ...`, `feat(perception): ...`, `feat(firmware): ...`, `fix(...): ...`,
   `docs(...): ...`, `test(...): ...`.
3. Before pushing: run `python3 scripts/validate_workspace.py` (must be `RESULT: PASS`) and,
   on the lab machine, `colcon build --symlink-install` + the relevant launch smoke test.
4. Open a pull request `feat/<area> → main`; another member reviews; squash-merge with a
   message describing the contract impact (if any).
5. Hotfixes for shared files (`mini_bot_interfaces`, `mini_bot_description` contracts,
   `docs/HANDOFF.md`) use short-lived branches `fix/<topic>` off `main` and a PR.
6. Never force-push `main`; never commit generated artifacts (`build/`, `install/`, `log/`,
   `bags/`, `fault_bags/`, `metrics_output/`, `semantic_map.json`, `*.db3`, `*.bag`, `*.mcap`).
7. Tag milestones on `main` once experiments are frozen: `v0.1-scaffold`, `v0.2-sim`,
   `v0.3-fault-tolerance`, `v0.4-hardware`, `v1.0-paper`.

### Initial scaffold

The initial commit on `main` (`Initial scaffold: semantic-amr-ros2-humble FYP workspace &
proposal`) contains the complete workspace, all 8 packages, firmware stub, metrics/validation
scripts and documentation. Feature work starts from the branch table above.
