# ESP32 micro-ROS Firmware Stub (`esp32_micro_ros`)

Starter firmware for the real `mini_bot` base. It implements the same topic contract as the
Gazebo simulation so `mini_bot_bringup/launch/real.launch.py` can run the exact same SLAM,
semantic mapping, Nav2 and fault-tolerance stack with `use_sim_time:=false`.

> **Status:** hardware-dependent stub. It follows the micro-ROS Arduino Humble API
> (`rclc`, `rcl`, `micro_ros_arduino.h`) but has **not** been compiled or tuned on a board
> yet. Everything marked `TODO(hw)` in `main.cpp` must be verified during hardware bring-up.

---

## Topic contract (namespace `/bot_1`, node `/bot_1/mini_bot_esp32`)

| Direction | Topic | Type | QoS | Frame / notes |
|---|---|---|---|---|
| Publish | `/bot_1/odom` | `nav_msgs/Odometry` | reliable, 20 Hz | `odom` → `base_footprint`; fused wheel odometry |
| Publish | `/bot_1/joint_states` | `sensor_msgs/JointState` | reliable, 20 Hz | `left_wheel_joint`, `right_wheel_joint` (position/velocity rad, rad/s) |
| Publish | `/bot_1/imu` | `sensor_msgs/Imu` | reliable, 20 Hz | `imu_link`; MPU6050 accel (m/s²) + gyro (rad/s), orientation covariance `-1` |
| Subscribe | `/bot_1/cmd_vel` | `geometry_msgs/Twist` | reliable | `linear.x` [m/s], `angular.z` [rad/s]; 0.5 s timeout stops the wheels |

Why reliable for `/bot_1/odom`? Nav2 (`controller_server`, `bt_navigator`) and SLAM Toolbox
subscribe with the default reliable QoS, so a best-effort publisher would be QoS-incompatible.
The firmware uses `rclc_publisher_init_default` (reliable) for every publisher.

On the ROS 2 side these files complete the TF tree:

* `robot_state_publisher` (`/bot_1/robot_state_publisher`) combines the URDF with
  `/bot_1/joint_states` to broadcast wheel TFs.
* `mini_bot_control/scripts/odom_tf_broadcaster.py` converts `/bot_1/odom` into the
  `odom → base_footprint` TF (started by `control.launch.py use_sim:=false`).
* SLAM Toolbox adds `map → odom`; `semantic_mapper` and Nav2 consume the same topics as in simulation.

---

## Hardware assumed (base bot)

| Component | Notes |
|---|---|
| ESP32 DevKit v1 (ESP32-WROOM-32) | 3.3 V logic; powered from the 5 V buck output |
| TB6612FNG dual motor driver | STBY driven HIGH (GPIO 4) |
| 2× TT DC gear motors + encoders | 1:48 gearbox, 11 PPR magnetic quadrature encoder per motor shaft |
| MPU6050 | I2C at 0x68, mounted flat with X forward / Y left / Z up |
| 2S 18650 pack + buck converter | 7.4 V VM for motors, 5 V for ESP32/MPU6050, common ground |

### Wiring table (defaults in `main.cpp`)

| Function | ESP32 GPIO | Notes |
|---|---|---|
| Left motor PWM / AIN1 / AIN2 | 25 / 26 / 27 | TB6612FNG channel A |
| Right motor PWM / BIN1 / BIN2 | 14 / 12 / 13 | TB6612FNG channel B |
| Motor driver STBY | 4 | Drive HIGH; can also be tied to 3V3 |
| Left encoder A / B | 34 / 35 | **Input-only, no internal pull-ups** — add 10 kΩ pull-ups to 3V3 if the encoder PCB has none |
| Right encoder A / B | 32 / 33 | Internal pull-ups enabled (`INPUT_PULLUP`) |
| MPU6050 SDA / SCL | 21 / 22 | `Wire` defaults, 400 kHz |
| Status LED | 2 | Onboard LED; solid when the micro-ROS agent is connected |

Power: battery → fuse/switch → 5 V buck → ESP32 `VIN`/5V pin, MPU6050 `VCC`, TB6612FNG `VCC`;
7.4 V VM directly to TB6612FNG `VM` (check the motor's voltage rating); all grounds common.
**Never** connect the 7.4 V rail to ESP32 pins.

---

## Build and flash (Arduino IDE)

1. Install **Arduino IDE 2.x**, add the ESP32 board package (**Espressif Arduino-ESP32 2.0.x**;
   the `micro_ros_arduino` Humble library targets the 2.x LEDC API used in `main.cpp`), and
   select **Board: ESP32 Dev Module**.
2. Install the micro-ROS Arduino library from the `humble` branch:
   ```bash
   cd ~/Arduino/libraries
   git clone --branch humble https://github.com/micro-ROS/micro_ros_arduino.git
   cd micro_ros_arduino
   docker pull microros/micro_ros_static_library_builder:humble
   docker run --rm -v $(pwd):/project --env MICROROS_LIBRARY_FOLDER=micro_ros_arduino microros/micro_ros_static_library_builder:humble
   ```
   (The library build produces the precompiled `libmicroros.a` for the selected board.)
3. Copy `firmware/esp32_micro_ros/main.cpp` to a sketch folder with the same name
   (`esp32_micro_ros/esp32_micro_ros.ino` or open `main.cpp` inside the sketch directory),
   edit the `WIFI_SSID`, `WIFI_PASS`, `AGENT_IP` constants at the top, and compile/upload.
4. The ESP32 only uses the 2.4 GHz band — make sure laptop and ESP32 are on the same 2.4 GHz LAN.

### Transport modes

| Mode | `USE_WIFI_TRANSPORT` | Agent command on the laptop (Ubuntu 22.04) |
|---|---|---|
| Wi-Fi UDP (default, Experiment C) | `1` | `ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888 -v4` |
| USB-UART serial | `0` | `ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200 -v4` |

`real.launch.py` can start the agent for you (optional, the `micro_ros_agent` apt package is
not part of `rosdep` key installation — see `docs/HANDOFF.md`):

```bash
ros2 launch mini_bot_bringup real.launch.py micro_ros_agent:=true micro_ros_transport:=udp4
```

---

## Behaviour details

* **Agent reconnection:** the state machine from the upstream `micro-ros_reconnection_example`
  waits for the agent (`rmw_uros_ping_agent`), creates the entities, pings every second, and
  destroys/recreates all entities when the agent goes away. Motors are stopped on disconnect
  and whenever `/bot_1/cmd_vel` is older than `CMD_TIMEOUT_MS` (500 ms).
* **Time sync:** `rmw_uros_sync_session(1000)` on connect and every 10 s afterwards;
  timestamps come from `rmw_uros_epoch_millis()`.
* **Odometry:** quadrature encoder ISRs → ticks → wheel angles → differential drive
  integration (`WHEEL_RADIUS_M = 0.04`, `TRACK_WIDTH_M = 0.21`, matching the URDF and
  `diff_drive_controller.yaml`). Measured wheel speeds are EMA-filtered and used both for the
  `/bot_1/odom` twist and the wheel-speed P controller.
* **IMU:** MPU6050 ±2 g / ±250 °/s; `orientation_covariance[0] = -1` per REP-145.
* **Motor control:** P + feed-forward (`VEL_KFF`, `VEL_KP`) per wheel with 8-bit LEDC PWM at
  20 kHz; output inverted by `LEFT_MOTOR_INVERT` / `RIGHT_MOTOR_INVERT` if a motor is wired
  backwards.

## Calibration and bring-up checklist (`TODO(hw)`)

1. **Encoder signs:** lift the wheels, run `ros2 topic echo /bot_1/joint_states`, spin each
   wheel forward by hand; both positions must increase. If one decreases, swap its A/B pins or
   flip `LEFT_ENCODER_SIGN` / `RIGHT_ENCODER_SIGN`.
2. **Motor directions:** with the robot on blocks send
   `ros2 topic pub -r 10 /bot_1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"`; both
   wheels must drive forward. Flip `*_MOTOR_INVERT` otherwise.
3. **Counts per wheel revolution:** push the robot straight for 1.00 m and compare with
   `ros2 topic echo /bot_1/odom`; adjust `COUNTS_PER_WHEEL_REV` (default 2112 =
   11 PPR × 48 × 4) until the reported distance matches. Record the residual as odometry drift
   for Experiment A (`odom_drift_rms_m` in `scripts/extract_metrics.py`).
4. **Velocity tuning:** tune `VEL_KFF` (feed-forward) first, then `VEL_KP`; a PI loop with
   anti-windup can replace the P loop if steady-state error exceeds ~5 %.
5. **MPU6050:** verify WHO_AM_I returns 0x68; add gyro bias calibration at boot (average 500
   stationary samples) if `/bot_1/imu` shows a yaw-rate offset.
6. **Wi-Fi profile (Experiment C):** record agent-side ping/RTT, ESP32 FreeRTOS task CPU and
   free heap (e.g. with a small diagnostics publisher or serial log), laptop CPU/RSS, and
   RSSI; store as CSV for `scripts/extract_metrics.py --experiment embedded_profile`.

## Files

| File | Purpose |
|---|---|
| `main.cpp` | Complete starter firmware (micro-ROS node `mini_bot_esp32` in `/bot_1`). |
| `README.md` | This document: wiring, build steps, topic contract, calibration checklist. |
