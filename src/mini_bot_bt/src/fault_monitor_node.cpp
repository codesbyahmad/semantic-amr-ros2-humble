// Copyright 2026 University of Lahore - BSRAI FYP (semantic-amr-ros2-humble)
// Licensed under the Apache License, Version 2.0.
//
// fault_monitor_node.cpp
// ======================
// ROS 2 Humble lifecycle node (namespace /bot_1, node name "fault_monitor")
// that implements the sensor-health watchdog of the fault-tolerant stack.
//
// Lifecycle behaviour (managed by nav2_lifecycle_manager with bond_timeout: 0.0):
//   unconfigured --configure--> inactive --activate--> active
//   The node is created in the inactive state and only evaluates timeouts while
//   it is active. Every transition is logged.
//
// Watchdog behaviour:
//   * Subscribes to /bot_1/scan (SensorDataQoS) and /bot_1/odom (reliable).
//   * Uses std::chrono::steady_clock, NOT ROS time, so a stalled /clock or a
//     paused simulation cannot hide a dead sensor.
//   * When either topic has been silent for longer than its timeout it enters
//     the FAULT state, logs an error and (optionally) launches a detached
//     rosbag2 capture:
//         nohup timeout -s INT <N>s ros2 bag record -o <dir>/fault_<stamp> ... &
//     A cooldown (bag_min_interval_sec) prevents overlapping captures.
//   * When both topics are healthy again it publishes a "recovered" status and
//     then returns to "ok".
//
// Status topic: /bot_1/fault_monitor/status  (std_msgs/String, transient local)
//   JSON example:
//   {"state":"fault","faults":["scan_timeout"],"active":true,
//    "scan_age_sec":2.310,"odom_age_sec":0.120,"scan_timeout_sec":1.500,
//    "odom_timeout_sec":1.500,"active_sec":12.500,"bag_triggered":true,
//    "stamp_sec":123.456}
//   state is one of: "ok", "fault", "recovered".
//
// scripts/extract_metrics.py parses this JSON for Experiment B (fault-recovery
// ablation: with vs. without Lifecycle + BehaviorTree.CPP + rosbag2).

#include <chrono>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/string.hpp"

namespace
{

using SteadyTime = std::chrono::steady_clock::time_point;

double seconds_between(const SteadyTime & start, const SteadyTime & end)
{
  return std::chrono::duration<double>(end - start).count();
}

std::string sanitize_for_shell(const std::string & input)
{
  std::string out;
  out.reserve(input.size());
  for (const char c : input) {
    if (c == '\'' || c == '\n' || c == '\r' || c == '"' || c == '`' || c == '$' || c == '\\') {
      continue;
    }
    out.push_back(c);
  }
  return out;
}

std::string join_faults(const std::vector<std::string> & faults)
{
  std::string out;
  for (size_t i = 0; i < faults.size(); ++i) {
    if (i > 0) {
      out += ",";
    }
    out += faults[i];
  }
  return out;
}

}  // namespace

class FaultMonitorNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  explicit FaultMonitorNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : rclcpp_lifecycle::LifecycleNode("fault_monitor", options)
  {
    // ------------------------------------------------------------- parameters
    scan_topic_ = declare_parameter<std::string>("scan_topic", "scan");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "odom");
    scan_timeout_sec_ = declare_parameter<double>("scan_timeout_sec", 1.5);
    odom_timeout_sec_ = declare_parameter<double>("odom_timeout_sec", 1.5);
    watchdog_period_sec_ = declare_parameter<double>("watchdog_period_sec", 0.5);
    startup_grace_sec_ = declare_parameter<double>("startup_grace_sec", 5.0);
    auto_bag_record_ = declare_parameter<bool>("auto_bag_record", true);
    bag_trigger_dir_ = declare_parameter<std::string>("bag_trigger_dir", "fault_bags");
    bag_duration_sec_ = declare_parameter<int>("bag_duration_sec", 15);
    bag_min_interval_sec_ = declare_parameter<double>("bag_min_interval_sec", 30.0);
    const std::vector<std::string> default_bag_topics = {
      "/bot_1/scan",
      "/bot_1/odom",
      "/bot_1/imu",
      "/bot_1/cmd_vel",
      "/bot_1/tf",
      "/bot_1/tf_static",
      "/bot_1/plan",
      "/bot_1/fault_monitor/status",
    };
    bag_topics_ = declare_parameter<std::vector<std::string>>(
      "bag_topics", default_bag_topics);

    if (watchdog_period_sec_ <= 0.05) {
      RCLCPP_WARN(
        get_logger(), "watchdog_period_sec=%.3f is too small; clamping to 0.05 s.",
        watchdog_period_sec_);
      watchdog_period_sec_ = 0.05;
    }
    if (bag_duration_sec_ <= 0) {
      bag_duration_sec_ = 1;
    }

    // ----------------------------------------------- publisher / subscriptions
    // Lifecycle publisher: it only emits messages while the node is ACTIVE.
    status_pub_ = create_publisher<std_msgs::msg::String>(
      "fault_monitor/status",
      rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());

    // Subscriptions are created at construction so that messages arriving
    // during the startup grace period already refresh the timestamps.
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic_, rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::LaserScan & /*msg*/) {on_scan();});
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, rclcpp::QoS(rclcpp::KeepLast(10)),
      [this](const nav_msgs::msg::Odometry & /*msg*/) {on_odom();});

    // The timer runs regardless of the lifecycle state; watchdog_tick() is
    // gated on active_.
    const auto period = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::duration<double>(watchdog_period_sec_));
    watchdog_timer_ = create_wall_timer(period, [this]() {watchdog_tick();});

    RCLCPP_INFO(
      get_logger(),
      "fault_monitor constructed (state=unconfigured): scan_topic='%s', odom_topic='%s'",
      scan_topic_.c_str(), odom_topic_.c_str());
  }

  // ------------------------------------------------------- lifecycle callbacks
  CallbackReturn on_configure(const rclcpp_lifecycle::State & /*previous_state*/) override
  {
    RCLCPP_INFO(
      get_logger(),
      "Configuring fault_monitor: timeouts scan=%.2fs odom=%.2fs, period=%.2fs, "
      "grace=%.2fs, auto_bag_record=%s, bag_dir='%s', bag_duration=%ds",
      scan_timeout_sec_, odom_timeout_sec_, watchdog_period_sec_, startup_grace_sec_,
      auto_bag_record_ ? "true" : "false", bag_trigger_dir_.c_str(), bag_duration_sec_);
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override
  {
    const auto rc = LifecycleNode::on_activate(previous_state);
    if (rc != CallbackReturn::SUCCESS) {
      return rc;
    }
    active_ = true;
    fault_active_ = false;
    last_state_.clear();
    last_bag_trigger_valid_ = false;
    activation_time_ = std::chrono::steady_clock::now();
    RCLCPP_INFO(
      get_logger(),
      "fault_monitor ACTIVE: watching '%s' (timeout %.2fs) and '%s' (timeout %.2fs)",
      scan_topic_.c_str(), scan_timeout_sec_, odom_topic_.c_str(), odom_timeout_sec_);
    publish_status("ok", {}, false, activation_time_);
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override
  {
    active_ = false;
    const auto rc = LifecycleNode::on_deactivate(previous_state);
    RCLCPP_INFO(get_logger(), "fault_monitor deactivated; watchdog disabled.");
    return rc;
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & /*previous_state*/) override
  {
    active_ = false;
    RCLCPP_INFO(get_logger(), "fault_monitor cleaned up.");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & /*previous_state*/) override
  {
    active_ = false;
    RCLCPP_INFO(get_logger(), "fault_monitor shutting down.");
    return CallbackReturn::SUCCESS;
  }

private:
  // ----------------------------------------------------------- subscriptions
  void on_scan()
  {
    last_scan_ = std::chrono::steady_clock::now();
    scan_seen_ = true;
    ++scan_count_;
  }

  void on_odom()
  {
    last_odom_ = std::chrono::steady_clock::now();
    odom_seen_ = true;
    ++odom_count_;
  }

  // --------------------------------------------------------------- watchdog
  void watchdog_tick()
  {
    if (!active_) {
      return;
    }
    const SteadyTime now = std::chrono::steady_clock::now();
    if (seconds_between(activation_time_, now) < startup_grace_sec_) {
      return;  // allow DDS discovery and first sensor messages to arrive
    }

    const double scan_age = scan_seen_ ? seconds_between(last_scan_, now) : -1.0;
    const double odom_age = odom_seen_ ? seconds_between(last_odom_, now) : -1.0;
    const bool scan_stale = !scan_seen_ || scan_age > scan_timeout_sec_;
    const bool odom_stale = !odom_seen_ || odom_age > odom_timeout_sec_;

    std::vector<std::string> faults;
    if (scan_stale) {
      faults.emplace_back("scan_timeout");
    }
    if (odom_stale) {
      faults.emplace_back("odom_timeout");
    }

    if (!faults.empty()) {
      if (!fault_active_) {
        fault_active_ = true;
        RCLCPP_ERROR(
          get_logger(),
          "FAULT detected: %s (scan_age=%.3fs, odom_age=%.3fs; scan_msgs=%lu, odom_msgs=%lu)",
          join_faults(faults).c_str(), scan_age, odom_age,
          static_cast<unsigned long>(scan_count_),
          static_cast<unsigned long>(odom_count_));
        const bool bag_triggered = maybe_trigger_bag(faults);
        publish_status("fault", faults, bag_triggered, now);
      } else {
        publish_status("fault", faults, false, now);
      }
      return;
    }

    if (fault_active_) {
      fault_active_ = false;
      RCLCPP_INFO(
        get_logger(),
        "RECOVERED: '%s' and '%s' are healthy again (scan_msgs=%lu, odom_msgs=%lu).",
        scan_topic_.c_str(), odom_topic_.c_str(),
        static_cast<unsigned long>(scan_count_),
        static_cast<unsigned long>(odom_count_));
      publish_status("recovered", {}, false, now);
      return;
    }

    if (last_state_ != "ok") {
      publish_status("ok", {}, false, now);
    }
  }

  // ---------------------------------------------------------- bag triggering
  bool maybe_trigger_bag(const std::vector<std::string> & faults)
  {
    if (!auto_bag_record_) {
      return false;
    }
    const SteadyTime now = std::chrono::steady_clock::now();
    if (last_bag_trigger_valid_ &&
      seconds_between(last_bag_trigger_, now) < bag_min_interval_sec_)
    {
      RCLCPP_WARN(
        get_logger(),
        "Skipping rosbag2 capture: cooldown %.1fs has not elapsed since the previous capture.",
        bag_min_interval_sec_);
      return false;
    }

    const std::string dir = bag_trigger_dir_.empty() ? std::string(".") : bag_trigger_dir_;
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    if (ec) {
      RCLCPP_ERROR(
        get_logger(), "Cannot create bag_trigger_dir '%s': %s",
        dir.c_str(), ec.message().c_str());
      return false;
    }

    const std::time_t wall_time = std::chrono::system_clock::to_time_t(
      std::chrono::system_clock::now());
    std::tm tm_value{};
    localtime_r(&wall_time, &tm_value);
    char stamp[32] = {0};
    std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", &tm_value);

    const std::string bag_name = std::string("fault_") + stamp;
    const std::string bag_prefix = sanitize_for_shell(
      (std::filesystem::path(dir) / bag_name).string());
    const std::string log_path = sanitize_for_shell(
      (std::filesystem::path(dir) / (bag_name + ".log")).string());

    std::string command =
      "nohup timeout -s INT " + std::to_string(bag_duration_sec_) +
      "s ros2 bag record -o '" + bag_prefix + "'";
    for (const auto & topic : bag_topics_) {
      const std::string safe_topic = sanitize_for_shell(topic);
      if (!safe_topic.empty()) {
        command += " '" + safe_topic + "'";
      }
    }
    command += " > '" + log_path + "' 2>&1 &";

    last_bag_trigger_ = now;
    last_bag_trigger_valid_ = true;

    RCLCPP_WARN(
      get_logger(),
      "Triggering rosbag2 capture for %ds (faults=[%s]): %s",
      bag_duration_sec_, join_faults(faults).c_str(), bag_prefix.c_str());

    // Detach so the single-threaded executor (and the lifecycle services) are
    // never blocked by fork/exec of the ros2 CLI.
    std::thread([command]() {
        const int rc = std::system(command.c_str());
        (void)rc;
      }).detach();
    return true;
  }

  // ---------------------------------------------------------------- status
  void publish_status(
    const std::string & state,
    const std::vector<std::string> & faults,
    const bool bag_triggered,
    const SteadyTime & now)
  {
    last_state_ = state;
    if (!status_pub_ || !status_pub_->is_activated()) {
      return;
    }
    const double scan_age = scan_seen_ ? seconds_between(last_scan_, now) : -1.0;
    const double odom_age = odom_seen_ ? seconds_between(last_odom_, now) : -1.0;
    const double active_sec = seconds_between(activation_time_, now);

    std::ostringstream out;
    out << std::fixed << std::setprecision(3);
    out << "{\"state\":\"" << state << "\",\"faults\":[";
    for (size_t i = 0; i < faults.size(); ++i) {
      if (i > 0) {
        out << ",";
      }
      out << "\"" << faults[i] << "\"";
    }
    out << "],\"active\":" << (active_ ? "true" : "false")
        << ",\"scan_age_sec\":" << scan_age
        << ",\"odom_age_sec\":" << odom_age
        << ",\"scan_timeout_sec\":" << scan_timeout_sec_
        << ",\"odom_timeout_sec\":" << odom_timeout_sec_
        << ",\"active_sec\":" << active_sec
        << ",\"bag_triggered\":" << (bag_triggered ? "true" : "false")
        << ",\"stamp_sec\":" << now_seconds()
        << "}";

    std_msgs::msg::String msg;
    msg.data = out.str();
    status_pub_->publish(msg);
  }

  double now_seconds() const
  {
    try {
      return now().seconds();
    } catch (const std::exception &) {
      return 0.0;
    }
  }

  // ------------------------------------------------------------- parameters
  std::string scan_topic_;
  std::string odom_topic_;
  double scan_timeout_sec_{1.5};
  double odom_timeout_sec_{1.5};
  double watchdog_period_sec_{0.5};
  double startup_grace_sec_{5.0};
  bool auto_bag_record_{true};
  std::string bag_trigger_dir_{"fault_bags"};
  int bag_duration_sec_{15};
  double bag_min_interval_sec_{30.0};
  std::vector<std::string> bag_topics_;

  // ---------------------------------------------------------------- entities
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;

  // ------------------------------------------------------------------- state
  bool active_{false};
  bool fault_active_{false};
  bool scan_seen_{false};
  bool odom_seen_{false};
  std::string last_state_;
  uint64_t scan_count_{0};
  uint64_t odom_count_{0};
  SteadyTime activation_time_{};
  SteadyTime last_scan_{};
  SteadyTime last_odom_{};
  SteadyTime last_bag_trigger_{};
  bool last_bag_trigger_valid_{false};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<FaultMonitorNode>();
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
