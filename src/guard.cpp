#include "nonlinear_robust_controller/ros_common.hpp"
#include <iostream>
using namespace burger;
class Guard : public rclcpp::Node {
  Settings cfg;
  bool active = false, valid = false;
  V2 command{};
  double received = 0, last_stamp = 0, prev = steady(), prev_epoch = epoch();
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr stamped_pub;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr sub;
  rclcpp::Service<Trigger>::SharedPtr enable, disable;
  rclcpp::TimerBase::SharedPtr timer;
  void publish(V2 u = {}) {
    geometry_msgs::msg::Twist t;
    t.linear.x = u[0];
    t.angular.z = u[1];
    if (cfg.stamped) {
      geometry_msgs::msg::TwistStamped m;
      m.header.stamp = now();
      m.header.frame_id = cfg.base;
      m.twist = t;
      stamped_pub->publish(m);
    } else
      pub->publish(t);
  }
  bool fresh() {
    double age = epoch() - last_stamp;
    return valid && steady() - received <= cfg.c.timeout && age >= -cfg.c.future &&
           age <= cfg.c.timeout;
  }
  void halt(const char *why) {
    bool changed = active;
    active = false;
    valid = false;
    publish();
    if (changed)
      RCLCPP_WARN(get_logger(), "%s", why);
  }
  bool driver() {
    for (const auto &e : get_subscriptions_info_by_topic("cmd_vel"))
      if (e.topic_type() ==
              (cfg.stamped ? "geometry_msgs/msg/TwistStamped" : "geometry_msgs/msg/Twist") &&
          e.node_name() != "burger_controller")
        return true;
    return false;
  }

public:
  Guard() : Node("burger_guard"), cfg(*this) {
    if (cfg.stamped)
      stamped_pub = create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel", 1);
    else
      pub = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 1);
    sub = create_subscription<geometry_msgs::msg::TwistStamped>(
        "tracking_cmd_vel", 1, [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr m) {
          auto &t = m->twist;
          double s = stamp(m->header.stamp), age = epoch() - s;
          V2 u{t.linear.x, t.angular.z};
          if (!envelope(u) ||
              !finite(std::array<double, 4>{t.linear.y, t.linear.z, t.angular.x, t.angular.y}) ||
              t.linear.y != 0 || t.linear.z != 0 || t.angular.x != 0 || t.angular.y != 0 ||
              m->header.frame_id != cfg.base || s <= last_stamp || s <= 0 || age > cfg.c.timeout ||
              age < -cfg.c.future) {
            last_stamp = s;
            halt("Commande invalide/perimee");
            return;
          }
          command = u;
          last_stamp = s;
          received = steady();
          valid = true;
        });
    enable = create_service<Trigger>("~/enable", [this](std::shared_ptr<Trigger::Request>,
                                                        std::shared_ptr<Trigger::Response> r) {
      r->success = cfg.enabled && fresh() && command[0] == 0 && command[1] == 0 &&
                   count_publishers("tracking_cmd_vel") == 1 && count_publishers("cmd_vel") == 1 &&
                   driver();
      if (r->success)
        active = true;
      r->message = r->success
                       ? "Relais actif"
                       : "Verifier allow_motion, commande zero fraiche, producteur unique, pilote";
    });
    disable = create_service<Trigger>("~/disable", [this](std::shared_ptr<Trigger::Request>,
                                                          std::shared_ptr<Trigger::Response> r) {
      halt("Arret operateur");
      r->success = true;
    });
    timer = create_wall_timer(std::chrono::milliseconds(20), [this] {
      double t = steady(), e = epoch(), dt = t - prev, ed = e - prev_epoch;
      prev = t;
      prev_epoch = e;
      if (dt > cfg.c.timeout || std::abs(dt - ed) > .1) {
        halt("Horloge/boucle relais interrompue");
        return;
      }
      if (active && !fresh()) {
        halt("Commande expiree : nouvelle activation requise");
        return;
      }
      publish(active ? command : V2{});
    });
  }
  ~Guard() {
    if (rclcpp::ok())
      publish();
  }
};
int main(int argc, char **argv) { return run_node<Guard>(argc, argv); }
