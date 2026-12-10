#include "nonlinear_robust_controller/ros_common.hpp"
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <iostream>
#include <nav_msgs/msg/path.hpp>
using namespace burger;
class Visualization : public rclcpp::Node {
  Settings cfg;
  nav_msgs::msg::Path reference, actual;
  bool built = false;
  double last_epoch = 0;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr rp, ap;
  rclcpp::Subscription<Wire>::SharedPtr sub;
  rclcpp::TimerBase::SharedPtr timer;
  geometry_msgs::msg::PoseStamped pose(V3 p) {
    geometry_msgs::msg::PoseStamped m;
    m.header.frame_id = cfg.frame;
    m.header.stamp = now();
    m.pose.position.x = p[0];
    m.pose.position.y = p[1];
    m.pose.orientation.z = std::sin(p[2] / 2);
    m.pose.orientation.w = std::cos(p[2] / 2);
    return m;
  }

public:
  Visualization() : Node("burger_visualization"), cfg(*this) {
    auto qos = rclcpp::QoS(1).transient_local();
    rp = create_publisher<nav_msgs::msg::Path>("reference_path", qos);
    ap = create_publisher<nav_msgs::msg::Path>("actual_path", qos);
    sub = create_subscription<Wire>("burger/telemetry", rclcpp::QoS(1).best_effort(),
                                    [this](Wire::ConstSharedPtr m) {
                                      const auto &d = m->data;
                                      if (d.size() != FIELD_COUNT || d[STATE] != RUNNING)
                                        return;
                                      if (!built) {
                                        Path p(cfg.c, {d[ORIGIN_X], d[ORIGIN_Y], d[ORIGIN_YAW]});
                                        for (int i = 0; i <= 180; ++i) {
                                          auto r = p.reference(p.duration * i / 180);
                                          reference.poses.push_back(pose({r[0], r[1], r[2]}));
                                        }
                                        built = true;
                                      }
                                      if (d[EPOCH] - last_epoch >= .19) {
                                        actual.poses.push_back(pose({d[X], d[Y], d[YAW]}));
                                        if (actual.poses.size() > 1000)
                                          actual.poses.erase(actual.poses.begin());
                                        last_epoch = d[EPOCH];
                                      }
                                    });
    timer = create_wall_timer(std::chrono::seconds(1), [this] {
      if (!built)
        return;
      reference.header.frame_id = actual.header.frame_id = cfg.frame;
      reference.header.stamp = actual.header.stamp = now();
      if (rp->get_subscription_count())
        rp->publish(reference);
      if (ap->get_subscription_count())
        ap->publish(actual);
    });
  }
};
int main(int argc, char **argv) { return run_node<Visualization>(argc, argv); }
