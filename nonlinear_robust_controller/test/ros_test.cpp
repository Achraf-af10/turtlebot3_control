#include "nonlinear_robust_controller/ros_common.hpp"
#include <iostream>
using namespace burger;
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto n = std::make_shared<rclcpp::Node>("fake_base");
  bool stamped = n->declare_parameter("stamped_cmd_vel", false), send_imu = true, nonzero = false;
  int state = IDLE;
  V2 cmd{};
  V3 pose{};
  auto odom = n->create_publisher<nav_msgs::msg::Odometry>("odom", 10);
  auto imu = n->create_publisher<sensor_msgs::msg::Imu>("imu", 10);
  auto oncmd = [&](const geometry_msgs::msg::Twist &t) {
    cmd = {t.linear.x, t.angular.z};
    nonzero |= std::abs(cmd[0]) + std::abs(cmd[1]) > 1e-8;
  };
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr subs;
  if (stamped)
    subs = n->create_subscription<geometry_msgs::msg::TwistStamped>(
        "cmd_vel", 10,
        [&](geometry_msgs::msg::TwistStamped::ConstSharedPtr m) { oncmd(m->twist); });
  else
    sub = n->create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", 10, [&](geometry_msgs::msg::Twist::ConstSharedPtr m) { oncmd(*m); });
  auto tel = n->create_subscription<Wire>("burger/telemetry", rclcpp::QoS(100).best_effort(),
                                          [&](Wire::ConstSharedPtr m) {
                                            if (m->data.size() == FIELD_COUNT)
                                              state = static_cast<int>(m->data[STATE]);
                                          });
  auto timer = n->create_wall_timer(std::chrono::milliseconds(50), [&] {
    pose[0] += .05 * cmd[0] * std::cos(pose[2]);
    pose[1] += .05 * cmd[0] * std::sin(pose[2]);
    pose[2] = wrap(pose[2] + .05 * cmd[1]);
    nav_msgs::msg::Odometry m;
    m.header.stamp = n->now();
    m.header.frame_id = "odom";
    m.child_frame_id = "base_footprint";
    m.pose.pose.position.x = pose[0];
    m.pose.pose.position.y = pose[1];
    m.pose.pose.orientation.z = std::sin(pose[2] / 2);
    m.pose.pose.orientation.w = std::cos(pose[2] / 2);
    m.twist.twist.linear.x = cmd[0];
    m.twist.twist.angular.z = cmd[1];
    odom->publish(m);
    if (send_imu) {
      sensor_msgs::msg::Imu i;
      i.header = m.header;
      i.header.frame_id = "imu_link";
      i.angular_velocity.z = cmd[1];
      imu->publish(i);
    }
  });
  rclcpp::executors::SingleThreadedExecutor ex;
  ex.add_node(n);
  auto pump = [&](double duration) {
    double end = steady() + duration;
    while (steady() < end)
      ex.spin_once(std::chrono::milliseconds(5));
  };
  auto start = n->create_client<Trigger>("burger_controller/start");
  auto stop = n->create_client<Trigger>("burger_controller/stop");
  auto call = [&](rclcpp::Client<Trigger>::SharedPtr client) {
    auto f = client->async_send_request(std::make_shared<Trigger::Request>());
    double end = steady() + 3;
    while (f.wait_for(std::chrono::seconds(0)) != std::future_status::ready && steady() < end)
      pump(.01);
    if (f.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
      throw std::runtime_error("service timeout");
    return f.get()->success;
  };
  try {
    pump(2);
    if (nonzero)
      throw std::runtime_error("startup movement");
    if (!start->service_is_ready() || !call(start))
      throw std::runtime_error("start rejected");
    pump(2);
    if (state != RUNNING || !nonzero)
      throw std::runtime_error("no RUNNING/nonzero command");
    send_imu = false;
    pump(.7);
    if (state != FAULT || cmd[0] != 0 || cmd[1] != 0)
      throw std::runtime_error("IMU loss did not latch stop");
    send_imu = true;
    pump(.3);
    if (state != FAULT)
      throw std::runtime_error("automatic restart");
    if (!call(stop))
      throw std::runtime_error("stop service");
    pump(.2);
    if (state != FAULT)
      throw std::runtime_error("fault overwritten by stop");
    if (call(start))
      throw std::runtime_error("second attempt accepted");
    std::cout << "ROS transport PASS\n";
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
