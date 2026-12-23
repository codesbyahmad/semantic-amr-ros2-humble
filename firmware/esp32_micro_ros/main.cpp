// mini_bot ESP32 micro-ROS firmware (starter stub)
// ================================================
// FYP: A Fault-Tolerant, Sim-to-Real Semantic SLAM and Navigation Stack on ROS 2 Humble
// Target board : ESP32 DevKit v1 (Arduino-ESP32 core 2.x + micro_ros_arduino "humble" branch)
// ROS 2 node   : /bot_1/mini_bot_esp32
//
// Topic contract (identical to the Gazebo simulation, see sim.launch.py):
//   publishes  /bot_1/odom          nav_msgs/Odometry        (frame odom -> child base_footprint)  [20 Hz]
//   publishes  /bot_1/joint_states  sensor_msgs/JointState   (left_wheel_joint, right_wheel_joint)  [20 Hz]
//   publishes  /bot_1/imu           sensor_msgs/Imu          (frame imu_link, MPU6050)              [20 Hz]
//   subscribes /bot_1/cmd_vel       geometry_msgs/Twist      (0.5 s timeout -> wheels stop)
//
// Hardware assumed (see README.md for the full wiring table):
//   * 2x TT DC gear motors with quadrature hall encoders, 1:48 gearbox, 11 PPR per motor shaft
//   * TB6612FNG dual H-bridge (PWM + direction pins, STBY tied high)
//   * MPU6050 IMU on I2C (SDA=21, SCL=22, address 0x68)
//   * 2S 18650 pack -> buck converter 5 V (electronics) + VM (motors), common ground
//
// Safety: if /bot_1/cmd_vel stops arriving for CMD_TIMEOUT_MS the wheel targets are set to 0
// (the P controller actively brakes) and all motion stops. The ROS 2 upper stack additionally
// monitors /bot_1/odom and /bot_1/scan in fault_monitor (mini_bot_bt).
//
// NOTE: this file is a HARDWARE-DEPENDENT STUB. It has been written against the micro-ROS
// Arduino Humble API (rclc, rcl, micro_ros_arduino.h) but must be compiled and calibrated on
// the real ESP32 before use (see TODOs at the bottom and firmware/esp32_micro_ros/README.md).

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <stdint.h>

#include <micro_ros_arduino.h>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rclc/timer.h>
#include <rmw_microros/rmw_microros.h>

#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>
#include <sensor_msgs/msg/imu.h>
#include <sensor_msgs/msg/joint_state.h>

// =====================================================================================
// 1. User configuration
// =====================================================================================

// 1 = Wi-Fi UDP transport to a laptop running `micro_ros_agent udp4 --port 8888`
// 0 = USB-UART serial transport (115200 baud, `micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200`)
#define USE_WIFI_TRANSPORT 1

#if USE_WIFI_TRANSPORT
// set_microros_wifi_transports() takes non-const char*, hence writable arrays.
char WIFI_SSID[] = "YOUR_WIFI_SSID";
char WIFI_PASS[] = "YOUR_WIFI_PASSWORD";
char AGENT_IP[] = "192.168.1.100";  // laptop running micro_ros_agent (same 2.4 GHz LAN as ESP32)
#define AGENT_PORT 8888
#endif

// ----------------------------------------------------------------- Robot geometry ----
// MUST match mini_bot_description/urdf/mini_bot.urdf.xacro and
// mini_bot_control/config/diff_drive_controller.yaml.
#define WHEEL_RADIUS_M 0.04f   // wheel radius [m]
#define TRACK_WIDTH_M 0.21f    // wheel separation (2 * 0.105 m) [m]

// ----------------------------------------------------------------- Encoder model -----
// Generic TT motor with magnetic quadrature encoder: 11 pulses per motor-shaft revolution,
// 1:48 gearbox. The ISRs count every edge on both channels (4x quadrature).
// TODO(calibrate): push the robot 1.0 m by hand and adjust COUNTS_PER_WHEEL_REV so that
// /bot_1/odom reports ~1.0 m, or compute it from a 10-wheel-revolution spin test.
#define ENCODER_PPR 11.0f
#define GEAR_RATIO 48.0f
#define QUADRATURE_EDGES 4.0f
#define COUNTS_PER_WHEEL_REV (ENCODER_PPR * GEAR_RATIO * QUADRATURE_EDGES)  // 2112
#define RAD_PER_COUNT (2.0f * (float)PI / COUNTS_PER_WHEEL_REV)

// Flip these if a wheel/encoder is mounted mirrored (1 = invert, 0 = keep).
#define LEFT_ENCODER_SIGN 1
#define RIGHT_ENCODER_SIGN 1
#define LEFT_MOTOR_INVERT 0
#define RIGHT_MOTOR_INVERT 0

// ----------------------------------------------------------------- Pin map -----------
// Left motor driver (TB6612FNG channel A)
#define LEFT_PWM_PIN 25
#define LEFT_IN1_PIN 26
#define LEFT_IN2_PIN 27
// Right motor driver (TB6612FNG channel B)
#define RIGHT_PWM_PIN 14
#define RIGHT_IN1_PIN 12
#define RIGHT_IN2_PIN 13
// TB6612FNG STBY (drive HIGH to enable the bridge; may also be tied to 3V3)
#define MOTOR_STBY_PIN 4

// Left encoder: GPIO34/35 are input-only and have NO internal pull-ups, so the encoder
// board must provide pull-ups (most hall/optical TT encoder PCBs do). Add 10 kOhm to 3V3
// if your board does not.
#define LEFT_ENC_A_PIN 34
#define LEFT_ENC_B_PIN 35
// Right encoder
#define RIGHT_ENC_A_PIN 32
#define RIGHT_ENC_B_PIN 33

// I2C (MPU6050)
#define I2C_SDA_PIN 21
#define I2C_SCL_PIN 22
#define MPU6050_ADDR 0x68

#define STATUS_LED_PIN 2  // onboard LED on most ESP32 DevKit v1 boards

// ----------------------------------------------------------------- PWM (LEDC) --------
// Arduino-ESP32 core 2.x API (ledcSetup / ledcAttachPin); the micro_ros_arduino Humble
// library is built against core 2.x. Port to ledcAttach() if you upgrade to core 3.x.
#define LEFT_PWM_CHANNEL 0
#define RIGHT_PWM_CHANNEL 1
#define PWM_FREQ_HZ 20000
#define PWM_RESOLUTION_BITS 8
#define PWM_MAX 255

// ----------------------------------------------------------------- Control -----------
#define CONTROL_LOOP_PERIOD_MS 50  // 20 Hz: odom, joint_states, IMU, motor PID
#define CMD_TIMEOUT_MS 500         // same value as diff_drive_controller.yaml cmd_vel_timeout
#define CMD_LINEAR_MAX 0.35f       // m/s   (controller.yaml max_velocity 0.35)
#define CMD_ANGULAR_MAX 1.2f       // rad/s (controller.yaml max_velocity 1.2)
#define VEL_KP 28.0f               // PWM per rad/s of wheel-speed error
#define VEL_KFF 13.0f              // feed-forward PWM per rad/s of wheel-speed target
#define ODOM_FILTER_ALPHA 0.35f    // EMA factor for measured wheel velocity

// =====================================================================================
// 2. Global state
// =====================================================================================

// Publish failures (agent hiccup etc.) are non-fatal: the reconnection state machine in
// loop() will rebuild the entities. RCCHECK is deliberately not used inside callbacks.
#define RCSOFTCHECK(fn) \
  do { \
    rcl_ret_t temp_rc = fn; \
    (void)temp_rc; \
  } while (0)

// ---- micro-ROS entities -------------------------------------------------------------
static rclc_support_t g_support;
static rcl_allocator_t g_allocator;
static rcl_node_t g_node;
static rclc_executor_t g_executor;
static rcl_publisher_t g_odom_pub;
static rcl_publisher_t g_imu_pub;
static rcl_publisher_t g_joint_pub;
static rcl_subscription_t g_cmd_sub;
static rcl_timer_t g_timer;

static bool g_support_ok = false;
static bool g_node_ok = false;
static bool g_odom_pub_ok = false;
static bool g_imu_pub_ok = false;
static bool g_joint_pub_ok = false;
static bool g_cmd_sub_ok = false;
static bool g_timer_ok = false;
static bool g_executor_ok = false;
static bool g_msgs_ok = false;

// ---- messages -----------------------------------------------------------------------
static geometry_msgs__msg__Twist g_cmd_msg;
static nav_msgs__msg__Odometry g_odom_msg;
static sensor_msgs__msg__Imu g_imu_msg;
static sensor_msgs__msg__JointState g_joint_msg;

// ---- agent connection state machine -------------------------------------------------
enum AgentState {
  WAITING_AGENT,
  AGENT_AVAILABLE,
  AGENT_CONNECTED,
  AGENT_DISCONNECTED
};
static AgentState g_state = WAITING_AGENT;

#define EXECUTE_EVERY_N_MS(MS, X) do { \
    static volatile int64_t init = -1; \
    if (init == -1) {init = uxr_millis();} \
    if (uxr_millis() - init > MS) {X; init = uxr_millis();} \
  } while (0)

// ---- encoders -----------------------------------------------------------------------
static const int8_t QUAD_TABLE[16] = {
  0, -1, 1, 0,
  1, 0, 0, -1,
  -1, 0, 0, 1,
  0, 1, -1, 0
};
static portMUX_TYPE g_encoder_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile int32_t g_left_ticks = 0;
static volatile int32_t g_right_ticks = 0;
static volatile uint8_t g_left_enc_state = 0;
static volatile uint8_t g_right_enc_state = 0;

// ---- odometry / control state -------------------------------------------------------
static float g_odom_x = 0.0f;
static float g_odom_y = 0.0f;
static float g_odom_theta = 0.0f;
static float g_joint_left_pos = 0.0f;   // rad
static float g_joint_right_pos = 0.0f;  // rad
static float g_meas_left_rad_s = 0.0f;
static float g_meas_right_rad_s = 0.0f;
static int32_t g_last_left_ticks = 0;
static int32_t g_last_right_ticks = 0;
static uint32_t g_last_step_us = 0;
static bool g_odom_initialized = false;

// ---- command state ------------------------------------------------------------------
static float g_target_v = 0.0f;
static float g_target_w = 0.0f;
static uint32_t g_last_cmd_ms = 0;

static bool g_mpu_ok = false;

// =====================================================================================
// 3. Small helpers
// =====================================================================================

static float clampFloat(float v, float lo, float hi)
{
  if (v < lo) {
    return lo;
  }
  if (v > hi) {
    return hi;
  }
  return v;
}

static float wrapAngle(float a)
{
  while (a > (float)PI) {
    a -= 2.0f * (float)PI;
  }
  while (a < -(float)PI) {
    a += 2.0f * (float)PI;
  }
  return a;
}

static void assignString(rosidl_runtime_c__String * field, const char * text)
{
  (void)rosidl_runtime_c__String__assign(field, text);
}

static builtin_interfaces__msg__Time makeStamp()
{
  builtin_interfaces__msg__Time stamp;
  int64_t ms = rmw_uros_epoch_millis();
  if (ms <= 0) {
    // Fallback when the agent did not provide a synchronized clock: time since boot.
    // SLAM/Nav2 will reject such stamps, so keep the agent time sync working.
    ms = (int64_t)millis();
  }
  stamp.sec = (int32_t)(ms / 1000);
  stamp.nanosec = (uint32_t)((ms % 1000) * 1000000);
  return stamp;
}

// =====================================================================================
// 4. Encoders
// =====================================================================================

void IRAM_ATTR leftEncoderISR()
{
  portENTER_CRITICAL_ISR(&g_encoder_mux);
  const uint8_t a = (uint8_t)digitalRead(LEFT_ENC_A_PIN);
  const uint8_t b = (uint8_t)digitalRead(LEFT_ENC_B_PIN);
  const uint8_t current = (uint8_t)((a << 1) | b);
  const uint8_t index = (uint8_t)((g_left_enc_state << 2) | current);
  g_left_ticks += QUAD_TABLE[index];
  g_left_enc_state = current;
  portEXIT_CRITICAL_ISR(&g_encoder_mux);
}

void IRAM_ATTR rightEncoderISR()
{
  portENTER_CRITICAL_ISR(&g_encoder_mux);
  const uint8_t a = (uint8_t)digitalRead(RIGHT_ENC_A_PIN);
  const uint8_t b = (uint8_t)digitalRead(RIGHT_ENC_B_PIN);
  const uint8_t current = (uint8_t)((a << 1) | b);
  const uint8_t index = (uint8_t)((g_right_enc_state << 2) | current);
  g_right_ticks += QUAD_TABLE[index];
  g_right_enc_state = current;
  portEXIT_CRITICAL_ISR(&g_encoder_mux);
}

static void readEncoderTicks(int32_t & left, int32_t & right)
{
  portENTER_CRITICAL(&g_encoder_mux);
  left = g_left_ticks;
  right = g_right_ticks;
  portEXIT_CRITICAL(&g_encoder_mux);
}

static void setupEncoders()
{
  // Input-only pins 34/35 have no internal pull-ups (external pull-ups required).
  pinMode(LEFT_ENC_A_PIN, INPUT);
  pinMode(LEFT_ENC_B_PIN, INPUT);
  pinMode(RIGHT_ENC_A_PIN, INPUT_PULLUP);
  pinMode(RIGHT_ENC_B_PIN, INPUT_PULLUP);

  const uint8_t la = (uint8_t)((digitalRead(LEFT_ENC_A_PIN) << 1) | digitalRead(LEFT_ENC_B_PIN));
  const uint8_t ra = (uint8_t)((digitalRead(RIGHT_ENC_A_PIN) << 1) | digitalRead(RIGHT_ENC_B_PIN));
  g_left_enc_state = la;
  g_right_enc_state = ra;

  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A_PIN), leftEncoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_B_PIN), leftEncoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A_PIN), rightEncoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_B_PIN), rightEncoderISR, CHANGE);
}

// =====================================================================================
// 5. Motors (TB6612FNG)
// =====================================================================================

static void setupMotors()
{
  pinMode(LEFT_IN1_PIN, OUTPUT);
  pinMode(LEFT_IN2_PIN, OUTPUT);
  pinMode(RIGHT_IN1_PIN, OUTPUT);
  pinMode(RIGHT_IN2_PIN, OUTPUT);
  pinMode(MOTOR_STBY_PIN, OUTPUT);
  digitalWrite(LEFT_IN1_PIN, LOW);
  digitalWrite(LEFT_IN2_PIN, LOW);
  digitalWrite(RIGHT_IN1_PIN, LOW);
  digitalWrite(RIGHT_IN2_PIN, LOW);
  digitalWrite(MOTOR_STBY_PIN, HIGH);

  (void)ledcSetup(LEFT_PWM_CHANNEL, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
  (void)ledcSetup(RIGHT_PWM_CHANNEL, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
  ledcAttachPin(LEFT_PWM_PIN, LEFT_PWM_CHANNEL);
  ledcAttachPin(RIGHT_PWM_PIN, RIGHT_PWM_CHANNEL);
  ledcWrite(LEFT_PWM_CHANNEL, 0);
  ledcWrite(RIGHT_PWM_CHANNEL, 0);
}

static void applyMotor(
  uint8_t pwm_channel, uint8_t in1, uint8_t in2, bool invert, float u)
{
  long pwm = lroundf(u);
  if (invert) {
    pwm = -pwm;
  }
  if (pwm > PWM_MAX) {
    pwm = PWM_MAX;
  }
  if (pwm < -PWM_MAX) {
    pwm = -PWM_MAX;
  }
  // Small dead-zone compensation so the gearbox overcomes static friction.
  if (pwm > 0 && pwm < 8) {
    pwm = 8;
  }
  if (pwm < 0 && pwm > -8) {
    pwm = -8;
  }

  if (pwm >= 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
    ledcWrite(pwm_channel, (uint32_t)pwm);
  } else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
    ledcWrite(pwm_channel, (uint32_t)(-pwm));
  }
}

static void stopMotors()
{
  ledcWrite(LEFT_PWM_CHANNEL, 0);
  ledcWrite(RIGHT_PWM_CHANNEL, 0);
  digitalWrite(LEFT_IN1_PIN, LOW);
  digitalWrite(LEFT_IN2_PIN, LOW);
  digitalWrite(RIGHT_IN1_PIN, LOW);
  digitalWrite(RIGHT_IN2_PIN, LOW);
}

// =====================================================================================
// 6. MPU6050 IMU
// =====================================================================================

static bool mpuWriteRegister(uint8_t reg, uint8_t value)
{
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission(true) == 0;
}

static bool mpuInit()
{
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x75);  // WHO_AM_I
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  if (Wire.requestFrom((uint8_t)MPU6050_ADDR, (size_t)1, true) != 1) {
    return false;
  }
  const uint8_t who = (uint8_t)Wire.read();
  if (who != 0x68 && who != 0x70 && who != 0x71 && who != 0x72 && who != 0x98) {
    return false;
  }

  bool ok = true;
  ok &= mpuWriteRegister(0x6B, 0x01);  // PWR_MGMT_1: wake up, PLL with X gyro reference
  ok &= mpuWriteRegister(0x1A, 0x03);  // CONFIG: DLPF ~44 Hz
  ok &= mpuWriteRegister(0x1B, 0x00);  // GYRO_CONFIG: +/-250 deg/s (131 LSB/(deg/s))
  ok &= mpuWriteRegister(0x1C, 0x00);  // ACCEL_CONFIG: +/-2 g (16384 LSB/g)
  return ok;
}

// Returns false if the I2C transaction failed. Updates g_imu_msg (frame imu_link).
static bool readMpu()
{
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x3B);  // ACCEL_XOUT_H
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  if (Wire.requestFrom((uint8_t)MPU6050_ADDR, (size_t)14, true) != 14) {
    return false;
  }

  const int16_t ax_raw = (int16_t)((Wire.read() << 8) | Wire.read());
  const int16_t ay_raw = (int16_t)((Wire.read() << 8) | Wire.read());
  const int16_t az_raw = (int16_t)((Wire.read() << 8) | Wire.read());
  (void)Wire.read();  // temperature high byte
  (void)Wire.read();  // temperature low byte
  const int16_t gx_raw = (int16_t)((Wire.read() << 8) | Wire.read());
  const int16_t gy_raw = (int16_t)((Wire.read() << 8) | Wire.read());
  const int16_t gz_raw = (int16_t)((Wire.read() << 8) | Wire.read());

  // MPU6050 axes are aligned with the robot if the board is mounted flat,
  // X pointing forward and Y pointing left (same as base_link).
  const float accel_scale = 9.80665f / 16384.0f;
  const float gyro_scale = ((float)PI / 180.0f) / 131.0f;

  g_imu_msg.linear_acceleration.x = (float)ax_raw * accel_scale;
  g_imu_msg.linear_acceleration.y = (float)ay_raw * accel_scale;
  g_imu_msg.linear_acceleration.z = (float)az_raw * accel_scale;
  g_imu_msg.angular_velocity.x = (float)gx_raw * gyro_scale;
  g_imu_msg.angular_velocity.y = (float)gy_raw * gyro_scale;
  g_imu_msg.angular_velocity.z = (float)gz_raw * gyro_scale;
  return true;
}

// =====================================================================================
// 7. ROS 2 callbacks
// =====================================================================================

static void cmdVelCallback(const void * msgin)
{
  const geometry_msgs__msg__Twist * msg = (const geometry_msgs__msg__Twist *)msgin;
  if (msg == NULL) {
    return;
  }
  g_target_v = (float)msg->linear.x;
  g_target_w = (float)msg->angular.z;
  g_last_cmd_ms = millis();
  if (g_last_cmd_ms == 0) {
    g_last_cmd_ms = 1;  // 0 is reserved for "no command received yet"
  }
}

static void timerCallback(rcl_timer_t * timer, int64_t last_call_time)
{
  (void)last_call_time;
  if (timer == NULL) {
    return;
  }

  const uint32_t now_us = micros();
  int32_t left_ticks = 0;
  int32_t right_ticks = 0;
  readEncoderTicks(left_ticks, right_ticks);

  if (!g_odom_initialized) {
    g_last_left_ticks = left_ticks;
    g_last_right_ticks = right_ticks;
    g_last_step_us = now_us;
    g_last_cmd_ms = 0;
    g_meas_left_rad_s = 0.0f;
    g_meas_right_rad_s = 0.0f;
    g_odom_initialized = true;
  }

  const uint32_t dt_us = now_us - g_last_step_us;
  g_last_step_us = now_us;
  float dt = (float)dt_us * 1e-6f;
  if (dt <= 0.0001f || dt > 0.25f) {
    dt = (float)CONTROL_LOOP_PERIOD_MS * 0.001f;
  }

  const int32_t d_left_ticks =
    (int32_t)(left_ticks - g_last_left_ticks) * (int32_t)LEFT_ENCODER_SIGN;
  const int32_t d_right_ticks =
    (int32_t)(right_ticks - g_last_right_ticks) * (int32_t)RIGHT_ENCODER_SIGN;
  g_last_left_ticks = left_ticks;
  g_last_right_ticks = right_ticks;

  const float d_left = (float)d_left_ticks * RAD_PER_COUNT;
  const float d_right = (float)d_right_ticks * RAD_PER_COUNT;
  g_joint_left_pos = wrapAngle(g_joint_left_pos + d_left);
  g_joint_right_pos = wrapAngle(g_joint_right_pos + d_right);

  // Differential-drive forward kinematics (matches diff_drive_controller):
  //   left wheel  is at +Y, right wheel at -Y; positive yaw (CCW) => right wheel faster.
  const float ds_left = d_left * WHEEL_RADIUS_M;
  const float ds_right = d_right * WHEEL_RADIUS_M;
  const float ds = 0.5f * (ds_left + ds_right);
  const float dtheta = (ds_right - ds_left) / TRACK_WIDTH_M;
  g_odom_x += ds * cosf(g_odom_theta + 0.5f * dtheta);
  g_odom_y += ds * sinf(g_odom_theta + 0.5f * dtheta);
  g_odom_theta = wrapAngle(g_odom_theta + dtheta);

  const float raw_left = d_left / dt;
  const float raw_right = d_right / dt;
  g_meas_left_rad_s =
    ODOM_FILTER_ALPHA * raw_left + (1.0f - ODOM_FILTER_ALPHA) * g_meas_left_rad_s;
  g_meas_right_rad_s =
    ODOM_FILTER_ALPHA * raw_right + (1.0f - ODOM_FILTER_ALPHA) * g_meas_right_rad_s;

  const builtin_interfaces__msg__Time stamp = makeStamp();

  // ---- /bot_1/odom ----------------------------------------------------------------
  g_odom_msg.header.stamp = stamp;
  g_odom_msg.pose.pose.position.x = (double)g_odom_x;
  g_odom_msg.pose.pose.position.y = (double)g_odom_y;
  g_odom_msg.pose.pose.position.z = 0.0;
  g_odom_msg.pose.pose.orientation.x = 0.0;
  g_odom_msg.pose.pose.orientation.y = 0.0;
  g_odom_msg.pose.pose.orientation.z = (double)sinf(0.5f * g_odom_theta);
  g_odom_msg.pose.pose.orientation.w = (double)cosf(0.5f * g_odom_theta);
  g_odom_msg.twist.twist.linear.x = (double)(
    WHEEL_RADIUS_M * 0.5f * (g_meas_left_rad_s + g_meas_right_rad_s));
  g_odom_msg.twist.twist.linear.y = 0.0;
  g_odom_msg.twist.twist.angular.z = (double)(
    WHEEL_RADIUS_M * (g_meas_right_rad_s - g_meas_left_rad_s) / TRACK_WIDTH_M);
  RCSOFTCHECK(rcl_publish(&g_odom_pub, &g_odom_msg, NULL));

  // ---- /bot_1/joint_states (feeds robot_state_publisher wheel TFs) -----------------
  g_joint_msg.header.stamp = stamp;
  g_joint_msg.position.data[0] = (double)g_joint_left_pos;
  g_joint_msg.position.data[1] = (double)g_joint_right_pos;
  g_joint_msg.velocity.data[0] = (double)g_meas_left_rad_s;
  g_joint_msg.velocity.data[1] = (double)g_meas_right_rad_s;
  g_joint_msg.effort.data[0] = 0.0;
  g_joint_msg.effort.data[1] = 0.0;
  RCSOFTCHECK(rcl_publish(&g_joint_pub, &g_joint_msg, NULL));

  // ---- /bot_1/imu ------------------------------------------------------------------
  g_imu_msg.header.stamp = stamp;
  if (g_mpu_ok && readMpu()) {
    RCSOFTCHECK(rcl_publish(&g_imu_pub, &g_imu_msg, NULL));
  }

  // ---- cmd_vel timeout + wheel velocity P controller -------------------------------
  float v_ref = 0.0f;
  float w_ref = 0.0f;
  if (g_last_cmd_ms != 0 && (uint32_t)(millis() - g_last_cmd_ms) <= CMD_TIMEOUT_MS) {
    v_ref = clampFloat(g_target_v, -CMD_LINEAR_MAX, CMD_LINEAR_MAX);
    w_ref = clampFloat(g_target_w, -CMD_ANGULAR_MAX, CMD_ANGULAR_MAX);
  }
  const float wl_ref = (v_ref - 0.5f * w_ref * TRACK_WIDTH_M) / WHEEL_RADIUS_M;
  const float wr_ref = (v_ref + 0.5f * w_ref * TRACK_WIDTH_M) / WHEEL_RADIUS_M;
  const float u_left = VEL_KFF * wl_ref + VEL_KP * (wl_ref - g_meas_left_rad_s);
  const float u_right = VEL_KFF * wr_ref + VEL_KP * (wr_ref - g_meas_right_rad_s);
  applyMotor(LEFT_PWM_CHANNEL, LEFT_IN1_PIN, LEFT_IN2_PIN, LEFT_MOTOR_INVERT != 0, u_left);
  applyMotor(RIGHT_PWM_CHANNEL, RIGHT_IN1_PIN, RIGHT_IN2_PIN, RIGHT_MOTOR_INVERT != 0, u_right);
}

// =====================================================================================
// 8. Entity lifecycle (create / destroy on agent connect / disconnect)
// =====================================================================================

static void destroyEntities()
{
  stopMotors();
  g_odom_initialized = false;
  g_last_cmd_ms = 0;
  g_target_v = 0.0f;
  g_target_w = 0.0f;

  if (g_support_ok) {
    rmw_context_t * rmw_context = rcl_context_get_rmw_context(&g_support.context);
    (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);
  }
  if (g_timer_ok) {
    (void)rcl_timer_fini(&g_timer);
    g_timer_ok = false;
  }
  if (g_cmd_sub_ok) {
    (void)rcl_subscription_fini(&g_cmd_sub, &g_node);
    g_cmd_sub_ok = false;
  }
  if (g_joint_pub_ok) {
    (void)rcl_publisher_fini(&g_joint_pub, &g_node);
    g_joint_pub_ok = false;
  }
  if (g_imu_pub_ok) {
    (void)rcl_publisher_fini(&g_imu_pub, &g_node);
    g_imu_pub_ok = false;
  }
  if (g_odom_pub_ok) {
    (void)rcl_publisher_fini(&g_odom_pub, &g_node);
    g_odom_pub_ok = false;
  }
  if (g_executor_ok) {
    (void)rclc_executor_fini(&g_executor);
    g_executor_ok = false;
  }
  if (g_msgs_ok) {
    (void)nav_msgs__msg__Odometry__fini(&g_odom_msg);
    (void)sensor_msgs__msg__Imu__fini(&g_imu_msg);
    (void)sensor_msgs__msg__JointState__fini(&g_joint_msg);
    g_msgs_ok = false;
  }
  if (g_node_ok) {
    (void)rcl_node_fini(&g_node);
    g_node_ok = false;
  }
  if (g_support_ok) {
    (void)rclc_support_fini(&g_support);
    g_support_ok = false;
  }
}

static void resetMessageMemory()
{
  g_odom_msg = nav_msgs__msg__Odometry();
  g_imu_msg = sensor_msgs__msg__Imu();
  g_joint_msg = sensor_msgs__msg__JointState();
  g_cmd_msg = geometry_msgs__msg__Twist();
}

static bool initMessages()
{
  resetMessageMemory();

  if (!nav_msgs__msg__Odometry__init(&g_odom_msg)) {
    return false;
  }
  if (!sensor_msgs__msg__Imu__init(&g_imu_msg)) {
    return false;
  }
  if (!sensor_msgs__msg__JointState__init(&g_joint_msg)) {
    return false;
  }

  // Odometry message metadata + covariance (same values as diff_drive_controller.yaml).
  assignString(&g_odom_msg.header.frame_id, "odom");
  assignString(&g_odom_msg.child_frame_id, "base_footprint");
  const double odom_diag[6] = {0.001, 0.001, 0.001, 0.001, 0.001, 0.03};
  for (int i = 0; i < 6; ++i) {
    g_odom_msg.pose.covariance[i * 7] = odom_diag[i];
    g_odom_msg.twist.covariance[i * 7] = odom_diag[i];
  }

  // IMU message metadata. Orientation is NOT estimated on the MCU (REP-145: -1 = unknown);
  // RViz/nav2 only consume the raw accelerometer and gyroscope.
  assignString(&g_imu_msg.header.frame_id, "imu_link");
  g_imu_msg.orientation.x = 0.0;
  g_imu_msg.orientation.y = 0.0;
  g_imu_msg.orientation.z = 0.0;
  g_imu_msg.orientation.w = 1.0;
  for (int i = 0; i < 9; ++i) {
    g_imu_msg.orientation_covariance[i] = 0.0;
    g_imu_msg.angular_velocity_covariance[i] = 0.0;
    g_imu_msg.linear_acceleration_covariance[i] = 0.0;
  }
  g_imu_msg.orientation_covariance[0] = -1.0;
  g_imu_msg.angular_velocity_covariance[0] = 0.0004;
  g_imu_msg.angular_velocity_covariance[4] = 0.0004;
  g_imu_msg.angular_velocity_covariance[8] = 0.0004;
  g_imu_msg.linear_acceleration_covariance[0] = 0.01;
  g_imu_msg.linear_acceleration_covariance[4] = 0.01;
  g_imu_msg.linear_acceleration_covariance[8] = 0.01;

  // JointState: fixed-size name/position/velocity/effort arrays of length 2.
  assignString(&g_joint_msg.header.frame_id, "base_link");
  if (!rosidl_runtime_c__String__Sequence__init(&g_joint_msg.name, 2)) {
    return false;
  }
  if (!rosidl_runtime_c__double__Sequence__init(&g_joint_msg.position, 2)) {
    return false;
  }
  if (!rosidl_runtime_c__double__Sequence__init(&g_joint_msg.velocity, 2)) {
    return false;
  }
  if (!rosidl_runtime_c__double__Sequence__init(&g_joint_msg.effort, 2)) {
    return false;
  }
  assignString(&g_joint_msg.name.data[0], "left_wheel_joint");
  assignString(&g_joint_msg.name.data[1], "right_wheel_joint");
  g_joint_msg.position.data[0] = 0.0;
  g_joint_msg.position.data[1] = 0.0;
  g_joint_msg.velocity.data[0] = 0.0;
  g_joint_msg.velocity.data[1] = 0.0;
  g_joint_msg.effort.data[0] = 0.0;
  g_joint_msg.effort.data[1] = 0.0;

  return true;
}

static bool createEntities()
{
  g_allocator = rcl_get_default_allocator();

  if (rclc_support_init(&g_support, 0, NULL, &g_allocator) != RCL_RET_OK) {
    return false;
  }
  g_support_ok = true;

  // Synchronize the MCU clock with the agent so message stamps are valid ROS time.
  (void)rmw_uros_sync_session(1000);

  // Node /bot_1/mini_bot_esp32: relative topic names below resolve under /bot_1.
  if (rclc_node_init_default(&g_node, "mini_bot_esp32", "/bot_1", &g_support) != RCL_RET_OK) {
    return false;
  }
  g_node_ok = true;

  // All publishers use the default RELIABLE QoS: Nav2, SLAM Toolbox and
  // robot_state_publisher subscribe reliably, so a best-effort publisher would
  // be QoS-incompatible with them.
  if (rclc_publisher_init_default(
      &g_odom_pub, &g_node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "odom") != RCL_RET_OK)
  {
    return false;
  }
  g_odom_pub_ok = true;

  if (rclc_publisher_init_default(
      &g_imu_pub, &g_node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), "imu") != RCL_RET_OK)
  {
    return false;
  }
  g_imu_pub_ok = true;

  if (rclc_publisher_init_default(
      &g_joint_pub, &g_node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState), "joint_states") != RCL_RET_OK)
  {
    return false;
  }
  g_joint_pub_ok = true;

  if (rclc_subscription_init_default(
      &g_cmd_sub, &g_node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel") != RCL_RET_OK)
  {
    return false;
  }
  g_cmd_sub_ok = true;

  if (rclc_timer_init_default(
      &g_timer, &g_support,
      RCL_MS_TO_NS(CONTROL_LOOP_PERIOD_MS), timerCallback) != RCL_RET_OK)
  {
    return false;
  }
  g_timer_ok = true;

  if (!initMessages()) {
    return false;
  }
  g_msgs_ok = true;

  g_executor = rclc_executor_get_zero_initialized_executor();
  if (rclc_executor_init(&g_executor, &g_support.context, 2, &g_allocator) != RCL_RET_OK) {
    return false;
  }
  g_executor_ok = true;

  if (rclc_executor_add_subscription(
      &g_executor, &g_cmd_sub, &g_cmd_msg, &cmdVelCallback, ON_NEW_DATA) != RCL_RET_OK)
  {
    return false;
  }
  if (rclc_executor_add_timer(&g_executor, &g_timer) != RCL_RET_OK) {
    return false;
  }

  return true;
}

// =====================================================================================
// 9. Arduino entry points
// =====================================================================================

void setup()
{
  pinMode(STATUS_LED_PIN, OUTPUT);
  digitalWrite(STATUS_LED_PIN, LOW);

  setupMotors();
  setupEncoders();

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(400000);
  g_mpu_ok = mpuInit();

  g_odom_x = 0.0f;
  g_odom_y = 0.0f;
  g_odom_theta = 0.0f;
  g_joint_left_pos = 0.0f;
  g_joint_right_pos = 0.0f;
  g_odom_initialized = false;
  g_state = WAITING_AGENT;

#if USE_WIFI_TRANSPORT
  set_microros_wifi_transports(WIFI_SSID, WIFI_PASS, AGENT_IP, AGENT_PORT);
#else
  // USB-UART transport on Serial @ 115200 (default arduino_transport_open()).
  Serial.begin(115200);
  set_microros_transports();
#endif
  delay(100);
}

void loop()
{
  switch (g_state) {
    case WAITING_AGENT:
      EXECUTE_EVERY_N_MS(
        500,
        g_state = (RMW_RET_OK == rmw_uros_ping_agent(100, 1)) ? AGENT_AVAILABLE : WAITING_AGENT;);
      break;

    case AGENT_AVAILABLE:
      g_state = createEntities() ? AGENT_CONNECTED : WAITING_AGENT;
      if (g_state == WAITING_AGENT) {
        destroyEntities();
      }
      break;

    case AGENT_CONNECTED:
      EXECUTE_EVERY_N_MS(
        1000,
        g_state = (RMW_RET_OK == rmw_uros_ping_agent(100, 1)) ?
        AGENT_CONNECTED : AGENT_DISCONNECTED;);
      if (g_state == AGENT_CONNECTED) {
        // Periodic clock re-sync (100 ms budget, every 10 s) to bound clock drift.
        EXECUTE_EVERY_N_MS(10000, (void)rmw_uros_sync_session(100););
        (void)rclc_executor_spin_some(&g_executor, RCL_MS_TO_NS(10));
      }
      break;

    case AGENT_DISCONNECTED:
      destroyEntities();
      g_state = WAITING_AGENT;
      break;

    default:
      g_state = WAITING_AGENT;
      break;
  }

  digitalWrite(STATUS_LED_PIN, g_state == AGENT_CONNECTED ? HIGH : LOW);
}

// =====================================================================================
// 10. TODOs for the hardware bring-up phase (firmware owner: Wassam Zaid)
// =====================================================================================
// TODO(hw): compile with Arduino-ESP32 core 2.0.x + micro_ros_arduino "humble" library.
// TODO(hw): verify encoder pull-ups on GPIO34/35 and confirm quadrature counting direction
//           for each wheel (LEFT_ENCODER_SIGN / RIGHT_ENCODER_SIGN).
// TODO(hw): calibrate COUNTS_PER_WHEEL_REV with a 1 m push test and log odometry drift.
// TODO(hw): tune VEL_KP / VEL_KFF on blocks; consider PI with anti-windup if needed.
// TODO(hw): calibrate MPU6050 gyro bias at boot (average 500 samples while stationary).
// TODO(hw): optional: publish battery voltage and Wi-Fi RSSI as diagnostics for
//           Experiment C (links to scripts/extract_metrics.py --experiment embedded_profile).
