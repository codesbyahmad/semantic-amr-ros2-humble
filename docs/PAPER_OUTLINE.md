# IEEE Conference Paper Outline

**Title:** A Fault-Tolerant, Sim-to-Real Semantic SLAM and Navigation Stack on ROS 2 Humble

**Authors:** Ahmad Sheraz (70177829), Ahetsam Umer (70177744), Wassam Zaid (70177917) —
BS Robotics & Artificial Intelligence (BSRAI), 5th Semester, Section B, The University of Lahore (UOL).

**Target format:** IEEE conference paper, **two-column** (`\documentclass[conference]{IEEEtran}`),
6–8 pages including references. The LaTeX skeleton below is ready to copy into `paper/main.tex`;
section contents are outlined, and the three experiments map 1:1 onto tables produced by
`scripts/extract_metrics.py` (`per_run.csv`, `summary.csv`, `summary.md`).

---

## LaTeX skeleton

```latex
\documentclass[conference]{IEEEtran}
\usepackage{amsmath,amssymb}
\usepackage{graphicx}
\usepackage{booktabs}
\usepackage{url}
\usepackage{siunitx}
\usepackage{cite}

\title{A Fault-Tolerant, Sim-to-Real Semantic SLAM and Navigation Stack on ROS 2 Humble}

\author{
  \IEEEauthorblockN{Ahmad Sheraz (70177829), Ahetsam Umer (70177744), Wassam Zaid (70177917)}
  \IEEEauthorblockA{BS Robotics \& Artificial Intelligence (BSRAI), 5th Sem, Section B\\
    The University of Lahore (UOL)}
}

\begin{document}
\maketitle

\begin{abstract}
% 150-250 words: problem, proposed unified ROS 2 Humble stack, three experiments, headline results.
\end{abstract}

\begin{IEEEkeywords}
ROS 2 Humble, semantic SLAM, Nav2, SLAM Toolbox, BehaviorTree.CPP, micro-ROS, ESP32,
fault tolerance, sim-to-real.
\end{IEEEkeywords}

\section{Introduction}
\section{Related Work}
\section{System Architecture and Methodology}
\section{Experimental Setup}
\section{Results}
\section{Discussion and Threats to Validity}
\section{Conclusion and Future Work}
\begin{thebibliography}{9}
% \bibitem{...} references
\end{thebibliography}
\end{document}
```

---

## 1. Abstract (150–250 words)

- Context: indoor service robots need semantic goals and resilience; sim results rarely transfer.
- Contribution: one ROS 2 Humble stack (8 packages, `/bot_1` namespace, isolated TF) running
  unchanged in Gazebo Classic 11 and on an ESP32 micro-ROS robot.
- Method: YOLOv8 semantic mapping with ground-plane projection, SLAM Toolbox, Nav2 with a
  custom BehaviorTree.CPP recovery tree, lifecycle `fault_monitor` with automatic `rosbag2`
  capture, semantic-goal action server.
- Evaluation: three experiments — Sim-to-Real parity, Fault-recovery ablation, and
  Wi-Fi DDS/micro-ROS profiling.
- Results: fill in success rate, path-length ratio, goal latency, odometry drift, recovery
  time, stopped fraction, and embedded latency p95 / CPU / RAM numbers from `summary.md`.

## 2. I. Introduction

- Motivation: natural-language / semantic goals ("go to the red crate") and robustness to
  sensor dropouts in low-cost indoor AMRs.
- Gaps: (i) semantic perception decoupled from navigation goals; (ii) no lifecycle-level
  liveness watchdog or evidence capture; (iii) sim and real stacks diverge.
- Contributions (bulleted):
  1. Unified ROS 2 Humble architecture and topic/TF contract shared by simulation and hardware.
  2. Semantic mapping (YOLOv8 + mock fallback) and semantic-goal resolution over Nav2.
  3. Lifecycle fault monitor with bounded automatic `rosbag2` fault capture and a recovery
     BehaviorTree.CPP tree.
  4. Low-cost ESP32 micro-ROS base (Wi-Fi UDP and serial transports) and a three-experiment
     evaluation protocol with an open metrics-extraction script.
- Paper organization paragraph.

## 3. II. Related Work

- Semantic SLAM and object-level mapping (label 15–20 references).
- ROS 2 / Nav2 navigation and behavior trees (BehaviorTree.CPP v3).
- Fault detection and recovery in mobile robot middleware (lifecycle nodes, watchdogs).
- Sim-to-real transfer and micro-ROS / embedded ROS 2 offloading.
- Gap statement leading to our contributions.

## 4. III. System Architecture and Methodology

Include `\begin{figure}[t]` with the architecture block diagram (redraw from
`docs/PROPOSAL.md`), and `\begin{figure}[t]` with the Gazebo arena (`arena.world`) and the
`mini_bot` URDF.

### A. Robot Model and Control
- Differential drive: wheel radius 0.04 m, track width 0.21 m, caster; frames `base_footprint
  -> base_link -> {left_wheel_link, right_wheel_link, caster_link, imu_link, laser_frame,
  camera_link -> camera_optical_frame}`.
- Sim: `ros2_control` + `gazebo_ros2_control` + `diff_drive_controller` (100 Hz).
- Real: ESP32 micro-ROS (TB6612FNG, quadrature encoders 2112 counts/rev, MPU6050, EMA + PI
  feed-forward wheel velocity control, 500 ms Twist timeout) + `odom_tf_broadcaster`.

### B. Semantic Mapping
- `semantic_mapper`: YOLOv8 on `/bot_1/camera/image_raw`, CameraInfo back-projection of
  bounding-box ground contact, TF lookup `map <- camera_optical_frame` with static fallback
  `[0.115, 0, 0.12]` / rpy `[-pi/2, 0, -pi/2]`, merge radius 0.75 m, stable ids, transient-local
  `SemanticMap` + atomic `semantic_map.json`, `get_semantic_object` service.
- Mock fallback for deterministic offline experiments; state clearly when active.

### C. SLAM and Navigation
- SLAM Toolbox online async (0.05 m resolution, `/bot_1/scan`, `map/odom/base_footprint`).
- Nav2: planner_server (NavFn), controller_server (DWB, max_vel_x 0.30 m/s, robot_radius 0.18 m),
  behavior_server, bt_navigator; custom BT `explore_and_recover.xml` with PipelineSequence,
  RateController, recovery Fallback, ClearEntireCostmap, Spin, Wait, BackUp.
- Semantic goal server: `/bot_1/resolve_semantic_goal` -> ranked candidate (confidence,
  distance) -> standoff pose 0.45 m -> `NavigateToPose`; optional `frontier_explorer`.

### D. Fault Tolerance and Lifecycle
- `fault_monitor` (`rclcpp_lifecycle::LifecycleNode`, `nav2_lifecycle_manager`,
  `autostart: true`, `bond_timeout: 0.0`): monitors `/bot_1/scan` and `/bot_1/odom` against
  `scan_timeout_sec` / `odom_timeout_sec` (1.5 s), `startup_grace_sec` 5 s, 0.5 s watchdog.
- Status JSON on `/bot_1/fault_monitor/status` (state `ok|fault|recovered`, faults list, ages,
  active duration, bag flag).
- Automatic `rosbag2` fault capture (15 s, `-o fault_bags/fault_<stamp>`, ≥30 s cooldown) for
  post-mortem evidence.

### E. Micro-ROS Firmware and Offloading
- micro-ROS (`micro_ros_arduino`, `humble`), node `mini_bot_esp32` in `/bot_1`; reliable
  publishers `odom`, `imu`, `joint_states`; subscriber `cmd_vel`; 50 ms timer; session
  ping/reconnect state machine; Wi-Fi UDP (default) vs. serial (115200 baud).
- Laptop offload: SLAM, Nav2, YOLOv8 and semantics run on the host; ESP32 runs low-level
  control + sensing only — the subject of Experiment 3.

### F. Implementation Notes
- 8 ROS 2 packages (`mini_bot_interfaces`, `mini_bot_description`, `mini_bot_control`,
  `mini_bot_slam`, `mini_bot_perception`, `mini_bot_nav`, `mini_bot_bt`, `mini_bot_bringup`);
  single command `ros2 launch mini_bot_bringup sim.launch.py` / `real.launch.py`.
- Static validation tool (`scripts/validate_workspace.py`) enforces frames, joints, topics and
  plugin alignment across URDF, YAML, C++/Python and launch files.

## 5. IV. Experimental Setup

This section defines the three **Experiments** (1–3) and their metric definitions; the results
go into Section V.

| Item | Value |
|---|---|
| Host laptop | CPU / RAM / GPU / Ubuntu 22.04 / ROS 2 Humble |
| Simulator | Gazebo Classic 11, `arena.world` |
| Real robot | `mini_bot` (ESP32, TB6612FNG, MPU6050, encoders, webcam, RPLIDAR A1M8/LD19 if funded) |
| Missions | N = 10–20 semantic goals per condition (report exact N) |
| Ground truth (sim) | `/ground_truth/odom` recorded alongside `/bot_1/odom` |
| Ground truth (real) | Tape-measured start/goal poses and landmark coordinates |
| Logging | `ros2 bag record` (sqlite3 `.db3`) + CSV firmware/host telemetry |
| Metrics tool | `python3 scripts/extract_metrics.py --experiment ...` |

**Experiment matrix**

| Exp. | Question | Independent variable | Conditions | Primary metrics |
|---|---|---|---|---|
| 1 | Does the stack behave the same in sim and real? | Environment | Gazebo Classic 11 vs. real `mini_bot` | success rate, path length, goal latency, odometry drift |
| 2 | Which fault-tolerance components matter? | Fault-tolerance stack | with vs. without Lifecycle + BehaviorTree.CPP recovery + `rosbag2` capture | recovery time, stopped-during-fault fraction, fault events, bag triggers |
| 3 | What does laptop offloading cost over Wi-Fi? | Transport / load | Wi-Fi DDS (`udp4`) vs. serial, idle vs. navigating | latency p50/p95/p99, ESP32 CPU, free heap (RAM), RSSI, laptop CPU/RAM |

### Experiment 1 — Sim-to-Real Parity Benchmark

- **Protocol:** identical mission script (semantic goals or waypoints) in `sim.launch.py` and
  `real.launch.py`; record bags for each run; compute metrics with
  `extract_metrics.py --experiment sim_to_real --manifest metrics/sim_to_real.csv`.
- **Definitions:**
  - *Success*: final robot position within `--goal-tolerance` (default 0.35 m) of the goal.
  - *Success rate*: successful runs / total runs per config.
  - *Path length*: integrated planar travel of `odom` from bag start to bag end (m).
  - *Goal latency*: time from first `/bot_1/plan` (or run start) to reaching the goal (s).
  - *Odometry drift*: `odom` dead-reckoning vs. `ground_truth/odom` (sim) — RMS and final
    drift (m), plus `map -> odom` correction magnitude; real runs use measured poses.
- **Analysis:** per-config mean/median/p95 in `summary.csv`; paired comparison across runs;
  report sim vs. real gaps and discuss causes (wheel slip, encoder resolution, timing).

### Experiment 2 — Fault-Recovery Ablation

- **Protocol:** during navigation, inject controlled faults (e.g. stop `/bot_1/scan` or
  `/bot_1/odom` for 3–5 s, or stall the controller). Compare conditions:
  - **B0 — Baseline:** fault-tolerance components disabled (no lifecycle management, default
    BT without custom recovery, no automatic `rosbag2` capture).
  - **B1 — +Lifecycle +BehaviorTree.CPP recovery:** `lifecycle_manager_navigation` +
    `explore_and_recover.xml` with clear-costmap/spin/wait/backup.
  - **B2 — Full stack:** B1 + `fault_monitor` watchdog and automatic `rosbag2` fault-window
    capture.
- **Fault windows:** taken from the manifest (`fault_start`, `fault_end`) or automatically from
  `/bot_1/fault_monitor/status` transitions (`state=fault` to `state=recovered`); the metrics
  script reports `fault_source`.
- **Definitions:** *recovery time* (fault onset to `recovered`/`ok` or motion resumption),
  *stopped-during-fault fraction* (samples with |vx| ≤ 0.02 m/s and |wz| ≤ 0.05 rad/s),
  *mean speed during fault*, *fault events*, *bag triggers*, *distance before/after fault*.
- **Run command:** `extract_metrics.py --experiment fault_ablation --manifest
  metrics/fault_ablation.csv --out-dir metrics_output`.
- **Expected evidence:** shorter recovery time and lower stopped fraction for B1/B2; B2 adds
  reproducible bag evidence per fault event.

### Experiment 3 — Embedded / Laptop-Offloaded Wi-Fi DDS + micro-ROS Profiling

- **Protocol:** log firmware and host telemetry to CSV (`latency_ms`/`rtt_ms`,
  `esp32_cpu_pct`/`cpu_pct`, `free_heap_bytes`, `rssi_dbm`, `laptop_cpu_pct`, `laptop_rss_mb`).
  Conditions: Wi-Fi UDP (`USE_WIFI_TRANSPORT 1`) vs. USB serial; idle vs. active navigation;
  optionally varying distance/obstacles between ESP32 and access point.
- **Metrics:** round-trip / command latency distribution (count, mean, median, p95, p99, max,
  min) from `extract_metrics.py --experiment embedded_profile --csv metrics/embedded_*.csv`;
  ESP32 CPU %, free-heap minimum (RAM headroom); Wi-Fi RSSI; host CPU % and RSS MB.
- **Goal:** quantify whether Wi-Fi DDS offloading is viable for closed-loop control at the
  Nav2 command rate (20 Hz controller, 50 ms firmware timer) and identify headroom.

## 6. V. Results

Populate tables from `metrics_output/summary.csv` and plots from `per_run.csv`. Placeholders:

```latex
\begin{table}[t]
\centering
\caption{Sim-to-Real Parity Benchmark (Experiment 1)}
\label{tab:sim2real}
\begin{tabular}{lcccc}
\toprule
Config & Success rate (\%) & Path length (m) & Goal latency (s) & Odom drift RMS (m) \\
\midrule
Gazebo Classic 11 & XX.X & X.XX & X.XX & X.XX \\
Real mini\_bot    & XX.X & X.XX & X.XX & X.XX \\
\bottomrule
\end{tabular}
\end{table}
```

```latex
\begin{table}[t]
\centering
\caption{Fault-Recovery Ablation (Experiment 2)}
\label{tab:fault}
\begin{tabular}{lcccc}
\toprule
Condition & Recovery time (s) & Stopped during fault (\%) & Fault events & Bag triggers \\
\midrule
B0 Baseline                  & X.XX & XX.X & N & 0 \\
B1 +Lifecycle +BT recovery   & X.XX & XX.X & N & 0 \\
B2 +fault\_monitor +rosbag2  & X.XX & XX.X & N & N \\
\bottomrule
\end{tabular}
\end{table}
```

```latex
\begin{table}[t]
\centering
\caption{Embedded and Laptop-Offload Profile (Experiment 3)}
\label{tab:embedded}
\begin{tabular}{lccccc}
\toprule
Condition & Latency p95 (ms) & ESP32 CPU (\%) & Free heap (KB) & RSSI (dBm) & Laptop CPU (\%) \\
\midrule
Wi-Fi UDP, idle        & XX.X & XX.X & XXXX & -XX & XX.X \\
Wi-Fi UDP, navigating  & XX.X & XX.X & XXXX & -XX & XX.X \\
Serial, navigating     & XX.X & XX.X & XXXX & --  & XX.X \\
\bottomrule
\end{tabular}
\end{table}
```

Figures:
- `\begin{figure}[t]` Fig. 1 — System architecture (Sec. III).
- `\begin{figure}[t]` Fig. 2 — Gazebo arena and real `mini_bot` (photos / render).
- `\begin{figure}[t]` Fig. 3 — Trajectories (sim vs. real) and odometry drift over time.
- `\begin{figure}[t]` Fig. 4 — Fault timeline (speed, scan age, status state) and latency CDF.

## 7. VI. Discussion and Threats to Validity

- Sim-to-real gap sources: wheel slip, floor friction, LiDAR noise, camera exposure, Wi-Fi.
- Internal validity: mock vs. YOLOv8 detections, ground-truth pose accuracy, fault injection
  repeatability, sample size N.
- External validity: single robot, single arena; generalisation to other robots/venues.
- Construct validity: definition of success tolerance, odometry drift matching windows.
- Ablation confound: B1 bundles lifecycle and BT recovery; discuss and propose per-component
  isolation as future work if not separately measured.

## 8. VII. Conclusion and Future Work

- Summarize the unified stack, the three experiments and headline quantitative findings.
- Future work: learned semantic maps, multi-floor navigation, on-device tinyML on ESP32,
  adaptive fault-tolerant BT recovery policies, multi-robot namespace scaling (`/bot_N`).

## 9. References (minimum suggested set)

1. ROS 2 Humble documentation (docs.ros.org/en/humble).
2. S. Macenski et al., "Robot Operating System 2: Design, architecture, and uses in the wild,"
   *Science Robotics*, 2022.
3. S. Macenski, I. Jambrecic, "SLAM Toolbox: SLAM for the dynamic world," *JOSS*, 2021.
4. S. Macenski et al., "Planetary exploration with Nav2" / Nav2 architecture papers.
5. M. Colledanchise, P. Ögren, *Behavior Trees in Robotics and AI*, CRC Press, 2018.
6. Ultralytics YOLOv8 documentation.
7. micro-ROS documentation (micro.ros.org).
8. One or two semantic SLAM / object-level mapping references and one sim-to-real reference.

## 10. Reproducibility Checklist

- [ ] Repository URL and commit hash stated (artifact: `semantic-amr-ros2-humble`).
- [ ] Exact ROS 2 Humble / Ubuntu 22.04 versions, Gazebo Classic 11 version.
- [ ] Launch commands for sim and real (`sim.launch.py`, `real.launch.py` arguments).
- [ ] Fault injection procedure and fault window source (`manifest` vs. `fault_monitor/status`).
- [ ] N runs per condition, seeds/world files, goal coordinates (`metrics/*.csv` manifests).
- [ ] Commands: `python3 scripts/extract_metrics.py --experiment {sim_to_real,fault_ablation,embedded_profile} ...`.
- [ ] Static validation output (`scripts/validate_workspace.py` summary count).
