# Final Year Project Proposal

## A Fault-Tolerant, Sim-to-Real Semantic SLAM and Navigation Stack on ROS 2 Humble

**Short name / repository:** `semantic-amr-ros2-humble`

## Team Roster

| # | Name | SAP ID | Role |
|---|---|---|---|
| 1 | Ahmad Sheraz | 70177829 | Group Leader — ROS 2 Architecture & Integration |
| 2 | Ahetsam Umer | 70177744 | Perception (YOLOv8), Semantic Mapping & Benchmarking |
| 3 | Wassam Zaid | 70177917 | Embedded micro-ROS (ESP32), Sensors & Hardware Bringup |

**Program:** BS Robotics & Artificial Intelligence (BSRAI), 5th Semester
**Section:** Section B
**Department / University:** The University of Lahore (UOL)

---

## Abstract

Autonomous mobile robots deployed indoors must navigate to *semantically described* goals
("go to the red crate", "stop in front of the cylinder") while tolerating sensor dropouts,
Wi-Fi loss and controller faults. Most student and research stacks are either simulation-only
prototypes or hardware-specific demos whose behaviour cannot be compared across the sim-to-real
gap. This project designs, implements and evaluates a single ROS 2 Humble stack — hosted in a
completely isolated workspace, `semantic-amr-ros2-humble` — that runs unchanged on a Gazebo
Classic 11 simulation and on a low-cost ESP32 micro-ROS differential-drive robot (`mini_bot`,
namespace `/bot_1`). The stack combines YOLOv8-based semantic mapping, SLAM Toolbox,
Nav2 with a custom BehaviorTree.CPP recovery tree, a `rclcpp_lifecycle` fault-monitor watchdog
with automatic `rosbag2` fault-window capture, and a semantic-goal action server. Evaluation is
organised as three experiments: (1) a sim-to-real parity benchmark, (2) a fault-recovery
ablation with and without lifecycle management, behaviour trees and automatic bag recording,
and (3) profiling of laptop-offloaded Wi-Fi DDS communication with the ESP32 in terms of
latency, CPU load and RAM usage. The proposal includes a complete bill of materials in PKR
with three funding scenarios, a risk-mitigation plan and a 20–24 week timeline.

## Problem Statement

Goal-directed indoor navigation requires more than geometric mapping. A useful service robot
must (i) understand human instructions that refer to object classes or colours rather than
coordinates, (ii) keep operating when a sensor stops publishing or a controller stalls, and
(iii) behave consistently on real hardware after being developed in simulation. Existing
student-level solutions typically address only one of these:

1. **Semantic gap** — classical SLAM and Nav2 reason over occupancy grids only; there is no
   bridge from detected objects (YOLOv8) to navigable goal poses near those objects.
2. **Fault intolerance** — a dropped scan or stalled odometry stream leaves Nav2 waiting
   indefinitely; no lifecycle watchdog observes topic liveness or records evidence for
   post-mortem analysis.
3. **Sim-to-real divergence** — simulation launch files hard-code Gazebo controllers, frames
   and topics that do not match the real firmware, so results obtained in Gazebo cannot be
   compared with the physical robot.
4. **Embedded resource constraints** — offloading SLAM, Nav2 and YOLOv8 to a laptop while the
   ESP32 only handles low-level control over Wi-Fi DDS/micro-ROS introduces latency and
   jitter that must be measured, not assumed.

## Gap Analysis

| Capability | Typical Student ROS 2 Stack | Commercial / Heavy AMR | `semantic-amr-ros2-humble` (Ours) |
|---|---|---|---|
| **Semantic Goal Grounding** | Geometric $(x,y)$ goals only | Proprietary cloud VLM stack | Local YOLOv8 + `CameraInfo`/TF projection → `SemanticMap` + `ResolveSemanticGoal` action |
| **Fault Tolerance** | Silent Nav2 hang on sensor drop | Expensive redundant PLC/IMU | `rclcpp_lifecycle` `fault_monitor` + custom BehaviorTree.CPP recovery + bounded `rosbag2` capture |
| **Sim-to-Real Contract** | Divergent Gazebo vs. hardware topics | Custom middleware abstraction | Identical `/bot_1` namespace, TF tree & `ros2_control` contract across Gazebo Classic 11 and ESP32 micro-ROS |
| **Embedded Profiling** | Unmeasured Wi-Fi latency | Onboard Jetson Orin ($>150\text{k}$ PKR) | Measured ESP32 micro-ROS UDP/Serial DDS offload latency, CPU & RAM via `extract_metrics.py` |

## Objectives

1. Build a reproducible ROS 2 Humble workspace (`semantic-amr-ros2-humble`, Ubuntu 22.04)
   with 8 packages, a single namespace (`/bot_1`), isolated TF (`/bot_1/tf`, `/bot_1/tf_static`)
   and a documented topic contract shared by simulation and real hardware.
2. Implement a differential-drive `mini_bot` with a URDF/Xacro model, `ros2_control`
   (`diff_drive_controller` + `joint_state_broadcaster`) and Gazebo Classic 11 sensors
   (2D LiDAR, IMU, RGB camera).
3. Implement semantic mapping: YOLOv8 detection (with a deterministic mock fallback for
   offline development), ground-plane projection via `CameraInfo` and TF, merging, and
   publication of `mini_bot_interfaces/msg/SemanticMap` plus atomic JSON export.
4. Implement SLAM Toolbox online-async mapping and Nav2 navigation with a custom
   BehaviorTree.CPP tree that adds clear-costmap, spin, wait and backup recovery behaviours.
5. Implement a fault-tolerant semantic-goal action server (`/bot_1/resolve_semantic_goal`) and
   a lifecycle `fault_monitor` that detects scan/odometry timeouts, publishes machine-readable
   status and triggers bounded `rosbag2` recordings.
6. Provide ESP32 micro-ROS firmware (encoders, TB6612FNG motor driver, MPU6050 IMU, camera
   host) supporting both serial and Wi-Fi UDP transports.
7. Evaluate the stack with three experiments: sim-to-real parity, fault-recovery ablation and
   embedded/laptop-offload profiling, supported by an offline metrics extraction script.

## Scope

**In scope**

- ROS 2 Humble on Ubuntu 22.04; Gazebo Classic 11 simulation (`arena.world`).
- Single robot `mini_bot` in namespace `/bot_1`; differential drive with two driven wheels and
  symmetric front/rear low-profile recessed Ø12 mm ball transfer casters; 2D LiDAR, IMU, USB camera.
- Semantic mapping for a fixed set of detectable object classes/colours; semantic goal
  resolution by label or free-text query; optional frontier exploration.
- Fault monitoring of LiDAR and odometry liveness; lifecycle-controlled startup/shutdown;
  automatic fault bag capture; offline metrics extraction (`scripts/extract_metrics.py`).
- Low-cost hardware bring-up (ESP32 micro-ROS) and Wi-Fi DDS profiling.

**Out of scope**

- Multi-robot coordination, 3D SLAM, outdoor/GPS navigation, custom neural-network training
  (pre-trained YOLOv8 weights are used), deep-learning deployment on the ESP32, and
  certification/safety-rated hardware.

## Architecture Diagram

```text
                               ┌───────────────────── Laptop / ROS 2 Humble (Ubuntu 22.04, RMW: CycloneDDS) ─────────────────────┐
                               │                                                                                                 │
                               │  Topic bus: /bot_1/scan | /bot_1/odom | /bot_1/imu | /bot_1/joint_states | /bot_1/camera/*      │
 Gazebo Classic 11 (sim)     ┌─┼▶──────┬─────────────┬───────────────┬──────────────────┬──────────────────────────────────────  │
 ┌────────────────────────┐  │ │   scan│       scan+odom       joint_│ states    image  │                                        │
 │ arena.world            │  │ │       ▼             ▼               ▼                  ▼                                        │
 │ mini_bot (URDF / STL)  ├──┘ │  ┌────┴─────┐ ┌─────┴──────┐ ┌──────┴──────┐  ┌────────┴────────┐    ┌───────────────────────┐  │
 │ LiDAR / IMU / camera   │    │  │ SLAM     │ │ fault_     │ │ robot_state │  │ semantic_mapper │    │ /bot_1/semantic_map   │  │
 │ ros2_control + p3d     │    │  │ Toolbox  │ │ monitor    │ │ publisher   │  │ YOLOv8 / mock   ├───▶│ + semantic_map.json   │  │
 └───────────┴────────────┘    │  │ (async)  │ │ (lifecycle │ │ + odom_tf   │  │ ground proj.    │    │ (transient local)     │  │
             ▲                 │  └────┬─────┘ │ watchdog)  │ └──────┬──────┘  └─────────────────┘    └───────────┬───────────┘  │
             │ wheel vel cmds  │       │       └─────┬──────┘        │                                            │              │
             │ (ros2_control)  │       ▼             ▼               └─ /bot_1/tf, /bot_1/tf_static               │              │
             │                 │  /bot_1/map   /bot_1/fault_monitor/status                                        ▼              │
 ┌───────────┴────────────┐    │       │       (triggers rosbag2 fault_bags/*)             ┌──────────────────────┴───────────┐  │
 │ diff_drive_controller  │cmd │       ▼                                                   │ semantic_goal_server             │  │
 │ + joint_state_bcast    │vel │  ┌────┴────────────────────────────┐                      │ /bot_1/resolve_semantic_goal     │  │
 │ topic_tools relay      ┤◀───┼──┤ Nav2: planner_server (NavFn)    │   NavigateToPose     └─────────────┬────────────────────┘  │
 └────────────────────────┘    │  │ controller_server (DWB)         │◀───────────────────────────────────┘                       │
                               │  │ behavior_server, bt_navigator   │◀─ frontier_explorer (explore:=true)                        │
                               │  │ BT: explore_and_recover.xml     │◀─ lifecycle_manager_navigation                             │
                               │  └───────────────┬─────────────────┘   (autostart, bond_timeout: 0.0; + fault_monitor)          │
                               │                  │                                                                              │
                               │                  ▼                                                                              │
                               │  RViz2 (view_bot.rviz: map/scan/cam/TF)   scripts/extract_metrics.py ◀── bags (.db3) / CSV      │
                               │                                                                                                 │
                               └─────────────────────┬───────────────────────────────────────────────────────────────────────────┘
                                                     ▲▼  Wi-Fi DDS (udp4 :8888) or USB-UART serial (115200 baud)
                                                     ││
                               ┌─────────────────────┴┴──────────────────────────────────────────────────────────────────────────┐
                               │ ESP32 micro-ROS firmware (firmware/esp32_micro_ros/main.cpp), namespace /bot_1                  │
                               │ publishes /bot_1/odom, /bot_1/imu, /bot_1/joint_states; subscribes /bot_1/cmd_vel               │
                               │ TB6612FNG + TT motors + quadrature encoders, MPU6050 (I2C), 2S 18650; USB camera on host        │
                               └─────────────────────────────────────────────────────────────────────────────────────────────────┘
```

Key design rules:

- **Middleware reliability:** CycloneDDS (`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`) is recommended
  to avoid intermittent Fast-DDS `tf_help` lookup stalls under heavy SLAM + Nav2 load.
- **One namespace, one contract:** every node runs in `/bot_1`; sim and real launch files expose
  identical topics (`/bot_1/scan`, `/bot_1/odom`, `/bot_1/imu`, `/bot_1/cmd_vel`, ...).
- **Isolated TF:** every TF participant remaps `/tf → /bot_1/tf` and `/tf_static → /bot_1/tf_static`.
- **Same upper stack:** both `sim.launch.py` and `real.launch.py` start the same SLAM Toolbox,
  semantic mapper, Nav2, semantic-goal server, fault monitor and RViz2 nodes; only the base
  (Gazebo + `ros2_control` vs. ESP32 micro-ROS + `odom_tf_broadcaster`) differs.
- **Graceful degradation:** `semantic_mapper` works without YOLOv8 or `cv_bridge` (mock mode),
  `real.launch.py` can start the micro-ROS agent itself or use an external one.

## Methodology

1. **Requirements & interface freeze (Weeks 1–3).** Define the topic/TF contract, frames
   (`map → odom → base_footprint → base_link → ...`), message definitions
   (`SemanticObject`, `SemanticMap`, `GetSemanticObject`, `ResolveSemanticGoal`) and the
   workspace layout. Freeze 3-tier matte-black waffle-plate chassis (180 × 176 × 4 mm plates,
   8 brushed-silver hex standoffs, symmetric front/rear low-profile recessed Ø12 mm ball
   transfer casters at `x = ±0.070 m`, `z = -0.069 m`): wheel radius 0.04 m, track width
   0.21 m, `base_link` z = 0.075 m, `laser_frame` at `(0.015, 0, 0.091)` (world `z = 0.166 m`,
   clear 360° scan plane), `camera_link` at `(0.079, 0, 0.043)` (world `z = 0.118 m`),
   and `imu_link` at `(0, 0, 0.045)` (world `z = 0.120 m`).
2. **Simulation model (Weeks 3–6).** Author `mini_bot.urdf.xacro`, `gazebo_plugins.xacro`
   (ray LiDAR, IMU with `imu_link` frame, camera, `gazebo_ros_p3d` `/ground_truth/odom`)
   and `ros2_control.xacro`, backed by FreeCAD 26.3 parametric CAD & 18 watertight binary STL
   meshes (`cad/` → `src/mini_bot_description/meshes/`); build `arena.world` with walls and
   labelled props (crate, cylinder, partition, pedestal); tune `diff_drive_controller`.
3. **SLAM & navigation (Weeks 5–10).** Configure SLAM Toolbox online-async; configure Nav2
   (DWB + NavFn, costmaps referencing `/bot_1/scan` and frames `map`/`odom`/`base_footprint`);
   author the BehaviorTree.CPP tree `explore_and_recover.xml` with recovery behaviours; add
   optional `frontier_explorer`.
4. **Semantic perception & mapping (Weeks 6–12).** Implement `semantic_mapper` (YOLOv8,
   CameraInfo ground projection, TF `map ← camera_optical_frame` with static fallback, merge
   radius 0.75 m, atomic JSON write, `get_semantic_object` service) and
   `semantic_goal_server` (query → best object → collision-free standoff pose → Nav2
   `NavigateToPose`, feedback forwarding, travel-distance accounting).
5. **Fault tolerance (Weeks 9–14).** Implement `fault_monitor_node` as a
   `rclcpp_lifecycle::LifecycleNode` (scan/odom timeouts, watchdog period, startup grace,
   transient-local JSON status, bounded `rosbag2` capture via `ros2 bag record` with minimum
   interval); register it with `lifecycle_manager_navigation` (`bond_timeout: 0.0`).
6. **Embedded micro-ROS (Weeks 8–16).** Implement ESP32 firmware (quadrature encoder ISRs,
   velocity EMA + PI feed-forward motor control, MPU6050 over I2C, micro-ROS session
   management with ping/reconnect/sync, Twist timeout safety stop, Wi-Fi and serial transports).
7. **Hardware bring-up (Weeks 12–18).** Assemble the base bot, wire TB6612FNG/encoders/MPU6050, calibrate counts-per-revolution and track width, verify `/bot_1/odom` vs. ground
   truth, tune controller gains.
8. **Evaluation (Weeks 14–22).** Run the three experiments:
   - **Experiment A — Sim-to-real parity benchmark:** same mission set in Gazebo and on the
     real bot; record success rate, path length, goal latency and odometry drift (against
     `/ground_truth/odom` in sim and measured/tape ground truth in real runs) using
     `extract_metrics.py --experiment sim_to_real`.
   - **Experiment B — Fault-recovery ablation:** injected scan/odometry dropouts with and
     without lifecycle management + BehaviorTree.CPP recovery + `rosbag2` capture; record
     recovery time, stopped-during-fault fraction, fault events and bag triggers
     (`--experiment fault_ablation`).
   - **Experiment C — Embedded/offload profiling:** ESP32 Wi-Fi DDS + micro-ROS latency, CPU
     and RAM (free heap) vs. laptop CPU/RSS and RSSI during navigation; summarize with
     `--experiment embedded_profile`.
9. **Dissertation & paper (Weeks 18–24).** Write the IEEE two-column paper following
   `docs/PAPER_OUTLINE.md`, finalize the FYP report, prepare the demo and viva.

## Hardware BOM & Budget (PKR)

All prices are indicative Pakistani market (Lahore) retail prices in PKR and exclude shipping.
The LiDAR is the dominant cost, so three funding scenarios are presented.

### Base bot (no LiDAR; uses Gazebo-only LiDAR in simulation or a future sensor)

| Item | Qty | Unit range (PKR) | Subtotal (PKR) |
|---|---:|---:|---:|
| ESP32 DevKit v1 (30/38-pin) | 1 | 1,100 – 1,400 | 1,100 – 1,400 |
| MPU6050 GY-521 IMU module | 1 | 450 – 650 | 450 – 650 |
| TT gear motors with quadrature encoders | 2 | 850 – 1,200 | 1,700 – 2,400 |
| TB6612FNG dual motor driver | 1 | 500 – 800 | 500 – 800 |
| 2S 18650 Li-ion pack + charger + holder | 1 | 1,300 – 1,800 | 1,300 – 1,800 |
| Buck converter, power switch, fuse | 1 set | 450 – 700 | 450 – 700 |
| 3-tier waffle-plate chassis, 8 standoffs, 2× low-profile Ø12 mm ball transfer casters | 1 set | 1,100 – 1,600 | 1,100 – 1,600 |
| Jumper wires, connectors, heatshrink | 1 set | 400 – 650 | 400 – 650 |
| USB webcam (720p) | 1 | 1,000 – 1,500 | 1,000 – 1,500 |
| **Base bot total** | | | **8,000 – 11,500** |

### LiDAR add-on (needed for full autonomous real-world SLAM)

| Item | Qty | Unit range (PKR) | Subtotal (PKR) |
|---|---:|---:|---:|
| RPLIDAR A1M8 / LD19 2D LiDAR | 1 | 29,000 – 45,000 | 29,000 – 45,000 |
| Mount, USB-UART adapter, cabling | 1 set | 2,000 – 5,000 | 2,000 – 5,000 |
| **LiDAR add-on total** | | | **31,000 – 50,000** |


> **CAD vs. electrical BOM note:** The 3-tier FreeCAD assembly models conservative
> `L298N` driver and `3S 18650` battery mechanical envelopes plus a stereo-bar-style
> monocular RGB housing (single `/bot_1/camera/image_raw` stream, `640×480 @ 15 Hz`) for
> clearance checks. The target electrical BOM and ESP32 firmware specify `TB6612FNG` +
> `2S 18650` (7.4 V).

### Budget summary

| Scenario | Total (PKR) | Per member (3-way split) |
|---|---:|---:|
| **Gazebo-only** (no physical robot; simulation + firmware on existing ESP32) | **Rs. 0** | Rs. 0 |
| **Base bot** (ESP32 micro-ROS, encoders, IMU, camera; LiDAR simulated only) | **8,000 – 11,500** | 2,667 – 3,833 |
| **Full robot with new LiDAR** (base bot + LiDAR add-on) | **39,000 – 61,500** | **13,000 – 20,500** |

- If a member already owns a laptop/webcam or the department lends an RPLIDAR, the out-of-pocket
  cost drops accordingly; the Gazebo-only scenario costs **Rs. 0** and still exercises every
  software deliverable except physical calibration.
- Recommended funding target: **full robot with new LiDAR (Rs. 39,000 – 61,500)**, split
  three ways → **Rs. 13,000 – 20,500 per member**.

## Risk Mitigation

| Risk | Likelihood | Impact | Mitigation |
|---|---|---|---|
| LiDAR cost exceeds budget | High | High | Start in Gazebo-only scenario (Rs. 0); lender/used RPLIDAR; base bot tested with simulated scan injected via `/bot_1/scan` topic. |
| ESP32 Wi-Fi DDS latency/jitter | Medium | Medium | Fallback to USB serial transport (`micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200`); firmware supports both via `USE_WIFI_TRANSPORT`; Experiment C quantifies latency. |
| micro-ROS / ROS 2 version mismatch | Medium | High | Pin `micro_ros_arduino` `humble` branch; no Iron/Jazzy APIs; static validator enforces Humble API usage (e.g. no `rclc_timer_init_default2`). |
| Encoder noise / odometry drift | High | Medium | Quadrature lookup-table ISR, EMA filtering, calibration checklist (11 PPR × 48 gear × 4 = 2,112 counts/rev), SLAM Toolbox map→odom correction, drift metrics in Experiment A. |
| YOLOv8 unavailable/slow on lab laptops | Medium | Medium | `semantic_mapper` mock fallback (deterministic detections) keeps the stack demonstrable; YOLOv8 is optional and degrades gracefully. |
| TF conflicts between sim and real | Medium | High | All TF remapped under `/bot_1/tf` and `/bot_1/tf_static`; `tf_frame_prefix_enable: false`; validated by `scripts/validate_workspace.py`. |
| Fault monitor blocks lifecycle bring-up | Low | High | `bond_timeout: 0.0`; fault monitor is a proper lifecycle node; startup grace period avoids false positives during boot. |
| Bag recordings fill disk | Medium | Medium | `bag_duration_sec` bounded (15 s), `bag_min_interval_sec` (30 s cooldown), bags gitignored (`fault_bags/`). |
| Team member unavailability | Medium | Medium | Module ownership and Git branches (`feat/sim`, `feat/perception`, `feat/firmware`) isolate work; integration on `main` only by pull request. |
| Data loss / lost code | Low | High | Git repository on GitHub remote, atomic JSON writes, every artifact reproducible from launch files and scripts. |

## Timeline (20–24 weeks)

| Phase | Weeks | Key activities | Owner(s) | Deliverable |
|---|---|---|---|---|
| 1. Proposal & interface freeze | 1–3 | Literature review, topic/TF contract, message definitions, workspace skeleton | Ahmad (lead), all | Proposal, `mini_bot_interfaces`, repo scaffold |
| 2. Simulation & robot model | 3–6 | URDF/Xacro, Gazebo plugins, `arena.world`, `ros2_control`, controller tuning | Ahmad | `sim.launch.py` drives in Gazebo |
| 3. SLAM & Nav2 | 5–10 | SLAM Toolbox config, Nav2 params, BT tree `explore_and_recover.xml`, frontier explorer | Ahmad (lead), Ahetsam | Autonomous mapping/navigation in sim |
| 4. Semantic perception & mapping | 6–12 | `semantic_mapper`, YOLOv8 + mock, ground projection, JSON export, `semantic_goal_server` | Ahetsam | Semantic goals reachable in sim |
| 5. Fault tolerance | 9–14 | `fault_monitor_node` lifecycle, timeouts, status JSON, automatic `rosbag2` capture | Ahmad (lead), Ahetsam | Fault injection recovery demo, fault bags |
| 6. ESP32 micro-ROS firmware | 8–16 | Encoder ISRs, motor control, MPU6050, micro-ROS session & reconnect, serial/Wi-Fi transports | Wassam | Flashed firmware, topic bench tests |
| 7. Hardware bring-up | 12–18 | Chassis assembly, wiring, calibration, `real.launch.py` validation, odometry tuning | Wassam (lead), Ahmad | Driving real bot with `/bot_1/odom`, `/bot_1/cmd_vel` |
| 8. Evaluation experiments | 14–22 | Exp A sim-to-real parity, Exp B fault-recovery ablation, Exp C embedded profiling; metrics extraction | Ahetsam (lead), all | `metrics_output/per_run.csv`, `summary.csv`, `summary.md`, plots |
| 9. Paper & dissertation | 18–24 | IEEE paper per `docs/PAPER_OUTLINE.md`, FYP report, demo video, viva preparation | All | IEEE paper draft, final report, demo |

**Milestones:** M1 (Week 3) interface freeze & repo scaffold · M2 (Week 6) sim robot drives ·
M3 (Week 10) Nav2 + BT recovery in sim · M4 (Week 12) semantic goals in sim ·
M5 (Week 14) fault monitor + bag capture · M6 (Week 18) real robot bring-up complete ·
M7 (Week 22) all three experiments complete · M8 (Week 24) paper & dissertation submitted.

## Current Verified Status (December 2026)

| Milestone | Status | Measured Evidence |
| --- | --- | --- |
| Isolated ROS 2 Humble build | **PASS** | `colcon build --symlink-install`: **8/8 packages**, 0 failures; `validate_workspace.py`: **1186/1186** (Ubuntu 22.04) / **1149/1149** (Windows) |
| 3-tier waffle-plate CAD & meshes | **PASS** | 20 `.FCStd` parts, `.step` (45,684 ents), 18/18 watertight binary STLs (m), ground contact `0.000 mm` |
| Gazebo + RViz2 + TF + `/ground_truth/odom` | **PASS** | Level IMU (`imu_link`, `rpy ≈ 0.00°`), LiDAR `360/360` finite (`0.89–3.89 m`), `gazebo_ros_p3d` active |
| SLAM Toolbox + Nav2 + `semantic_mapper` | **PASS** | `/bot_1/map` live (`6.00×5.00 m`); `semantic_map.json` + `/bot_1/get_semantic_object` verified |
| End-to-end `resolve_semantic_goal` | **PASS** | `bottle_1` → Nav2 `NavigateToPose` reached target (`STATUS_SUCCEEDED`, `0.584 m` path length) |
| Fault monitor + BT recovery + `rosbag2` | **PASS** | `scan_timeout` → `bag_triggered=True` → `recovered` (1,174 msgs); `blocking_box` → costmap clears (×2) + `Spin` recovery (10,967 msgs) |
| Offline analytics (`extract_metrics.py`) | **PASS** | Parsed `.db3` bags into `per_run.csv`, `summary.csv`, `summary.md` |
| Quick-mode launchers (`v1.0.3`) | **PASS** | `scripts/env_shortcuts.sh` + 8 wrappers + `scripts/windows_shortcuts.ps1` + `open_cad.bat` verified |
| Quick-mode launchers (`v1.0.3`) | **PASS** | `scripts/env_shortcuts.sh` + 8 wrappers + `scripts/windows_shortcuts.ps1` + `open_cad.bat` verified |
| Hardware-only bring-up (pending) | Next | ESP32 micro-ROS flash/calibration (`TODO(hw)`), physical 2D LiDAR, YOLOv8 weights |
