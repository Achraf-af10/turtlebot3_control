#include "nonlinear_robust_controller/ros_common.hpp"
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
using namespace burger;
class Recorder : public rclcpp::Node {
  Settings cfg;
  std::filesystem::path folder;
  std::ofstream stream;
  bool healthy = true, received = false;
  double last_seq = 0;
  uint64_t missed = 0;
  int final_state = IDLE, final_fault = 0;
  rclcpp::Subscription<Wire>::SharedPtr sub;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ready;
  rclcpp::TimerBase::SharedPtr timer;
  void manifest() {
    std::ofstream f(folder / "status.txt");
    f << "schema=burger_cpp_v1\nstate=" << state_name(final_state)
      << "\nfault=" << fault_name(final_fault) << "\nreceived=" << received
      << "\nlogging_ok=" << healthy << "\nmissing_records=" << missed
      << "\ntorque_verified=false\nworld_accuracy_verified=false\n";
    if (!f)
      healthy = false;
  }

public:
  Recorder() : Node("burger_recorder"), cfg(*this) {
    const char *home = std::getenv("HOME");
    auto root = param<std::string>(*this, "output_directory",
                                   std::string(home ? home : ".") + "/burger_cpp_results");
    folder = std::filesystem::path(root) /
             (cfg.trajectory + "_" + std::to_string(static_cast<uint64_t>(epoch() * 1e6)));
    if (!std::filesystem::create_directories(folder))
      throw std::runtime_error("dossier journal deja existant");
    stream.open(folder / "telemetry.csv");
    if (!stream)
      throw std::runtime_error("journal indisponible");
    stream << columns() << '\n' << std::setprecision(17);
    {
      std::ofstream f(folder / "parameters.txt");
      for (const auto &name : list_parameters({}, 10).names) {
        auto p = get_parameter(name);
        f << name << "=" << p.value_to_string() << '\n';
      }
      if (!f)
        throw std::runtime_error("parametres non sauvegardes");
    }
    ready = create_publisher<std_msgs::msg::Bool>("burger/recorder_ready",
                                                  rclcpp::QoS(1).best_effort());
    sub = create_subscription<Wire>("burger/telemetry", rclcpp::QoS(200).best_effort(),
                                    [this](Wire::ConstSharedPtr m) {
                                      const auto &d = m->data;
                                      if (d.size() != FIELD_COUNT || !finite(d)) {
                                        healthy = false;
                                        return;
                                      }
                                      if (received && d[SEQ] > last_seq + 1)
                                        missed += static_cast<uint64_t>(d[SEQ] - last_seq - 1);
                                      if (received && d[SEQ] <= last_seq) {
                                        healthy = false;
                                        return;
                                      }
                                      last_seq = d[SEQ];
                                      received = true;
                                      int old = final_state;
                                      final_state = static_cast<int>(d[STATE]);
                                      final_fault = static_cast<int>(d[FAULT_CODE]);
                                      for (size_t i = 0; i < d.size(); ++i)
                                        stream << (i ? "," : "") << d[i];
                                      stream << '\n';
                                      if (!stream)
                                        healthy = false;
                                      if (old != final_state) {
                                        stream.flush();
                                        manifest();
                                      }
                                    });
    timer = create_wall_timer(std::chrono::milliseconds(500), [this] {
      stream.flush();
      healthy = healthy && static_cast<bool>(stream);
      std_msgs::msg::Bool b;
      b.data = healthy;
      ready->publish(b);
    });
    manifest();
    RCLCPP_INFO(get_logger(), "JOURNAL : %s", folder.c_str());
  }
  ~Recorder() {
    stream.flush();
    healthy = healthy && static_cast<bool>(stream);
    stream.close();
    manifest();
    std::cerr << "RESULTAT : " << folder << '\n';
  }
};
int main(int argc, char **argv) { return run_node<Recorder>(argc, argv); }
