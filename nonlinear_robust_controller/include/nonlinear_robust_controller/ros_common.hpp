#pragma once
#include "runtime.hpp"
#include <csignal>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <iostream>
#include <mutex>
#include <nav_msgs/msg/odometry.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <thread>
namespace burger {
using Trigger = std_srvs::srv::Trigger;
using Wire = std_msgs::msg::Float64MultiArray;
inline double stamp(const builtin_interfaces::msg::Time &s) { return s.sec + s.nanosec * 1e-9; }
inline builtin_interfaces::msg::Time timestamp(double t) {
  return rclcpp::Time(static_cast<int64_t>(t * 1e9));
}
template <class T> T param(rclcpp::Node &n, const std::string &k, const T &v) {
  rcl_interfaces::msg::ParameterDescriptor d;
  d.read_only = true;
  return n.declare_parameter<T>(k, v, d);
}
struct Settings {
  Config c;
  std::string frame, base, imu, trajectory, disturbance;
  bool stamped, recording, enabled;
  explicit Settings(rclcpp::Node &n) {
    trajectory = param<std::string>(n, "trajectory", "circle");
    disturbance = param<std::string>(n, "disturbance", "none");
    if (trajectory != "circle" && trajectory != "eight")
      throw std::invalid_argument("trajectory");
    c.eight = trajectory == "eight";
    if (disturbance == "none")
      c.disturbance = 0;
    else if (disturbance == "linear")
      c.disturbance = 1;
    else if (disturbance == "angular")
      c.disturbance = 2;
    else if (disturbance == "both")
      c.disturbance = 3;
    else
      throw std::invalid_argument("disturbance");
#define P(x) c.x = param<double>(n, #x, c.x)
    P(speed);
    P(radius);
    P(a);
    P(b);
    P(ramp);
    P(settle);
    P(k1);
    P(k2);
    P(k3);
    P(timeout);
    P(future);
    P(max_gap);
    P(max_position);
    P(max_heading);
    P(max_distance);
    P(max_v);
    P(max_w);
    P(max_run);
#undef P
    for (int i = 0; i < 2; ++i) {
      std::string axis = i ? "angular" : "linear";
      c.lambda[i] = param<double>(n, axis + ".lambda", c.lambda[i]);
      c.rho[i] = param<double>(n, axis + ".rho", c.rho[i]);
      c.phi[i] = param<double>(n, axis + ".phi", c.phi[i]);
      c.filter[i] = param<double>(n, axis + ".filter", c.filter[i]);
      auto &m = c.axes[i];
#define M(x) m.x = param<double>(n, axis + "." + #x, m.x)
      M(gain);
      M(T);
      M(delay);
      M(lo);
      M(hi);
      M(acc);
      M(cmd);
      M(slew);
#undef M
    }
    frame = param<std::string>(n, "odom_frame", "odom");
    base = param<std::string>(n, "base_frame", "base_footprint");
    imu = param<std::string>(n, "imu_frame", "imu_link");
    stamped = param<bool>(n, "stamped_cmd_vel", false);
    recording = param<bool>(n, "recording", true);
    enabled = param<bool>(n, "allow_motion", false);
    if (n.get_parameter("use_sim_time").as_bool() || frame.empty() || base.empty() || imu.empty())
      throw std::invalid_argument("reperes/use_sim_time");
    c.validate();
    Path path(c);
    for (int k = 0; k <= 1000; ++k) {
      auto r = path.reference(path.duration * k / 1000);
      if (r[3] > .09 + 1e-9 || std::abs(r[4]) > .45 + 1e-9 || std::abs(r[5]) > .05 + 1e-9 ||
          std::abs(r[6]) > .30 + 1e-9)
        throw std::invalid_argument("reference hors domaine identifie");
    }
  }
};
inline double yaw(const geometry_msgs::msg::Quaternion &q) {
  double norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  if (!std::isfinite(norm) || std::abs(norm - 1) > .01)
    throw std::invalid_argument("quaternion");
  return std::atan2(2 * (q.w * q.z + q.x * q.y) / (norm * norm),
                    1 - 2 * (q.y * q.y + q.z * q.z) / (norm * norm));
}
inline volatile std::sig_atomic_t interrupted = 0;
inline void handle_signal(int) { interrupted = 1; }
template <class NodeType> int run_node(int argc, char **argv) {
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, handle_signal);
  std::signal(SIGTERM, handle_signal);
  try {
    auto node = std::make_shared<NodeType>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    while (rclcpp::ok() && !interrupted)
      executor.spin_once(std::chrono::milliseconds(20));
    executor.remove_node(node);
    node.reset();
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
} // namespace burger
