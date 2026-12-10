#include "nonlinear_robust_controller/ros_common.hpp"
#include <iostream>
using namespace burger;
class Controller : public rclcpp::Node {
  Settings cfg;
  Filter vf, wf;
  Input input;
  std::mutex mutex;
  Ring<Record, 128> output;
  std::thread worker;
  std::atomic<bool> quit{false}, stop_requested{false};
  std::atomic<int> invalid{0};
  std::atomic<int> visible_state{IDLE};
  bool used = false, enable_sent = false, forced_zero = false;
  uint64_t drops = 0;
  std::array<std::pair<double, V2>, 16> history{};
  size_t history_index = 0;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd;
  rclcpp::Publisher<Wire>::SharedPtr telemetry;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr actual;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr actual_stamped;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr recorder;
  rclcpp::Client<Trigger>::SharedPtr enable, disable;
  rclcpp::Service<Trigger>::SharedPtr start_service, stop_service;
  rclcpp::TimerBase::SharedPtr io_timer, graph_timer;
  void send(V2 u, double computed_epoch) {
    geometry_msgs::msg::TwistStamped m;
    m.header.stamp = timestamp(computed_epoch);
    m.header.frame_id = cfg.base;
    m.twist.linear.x = u[0];
    m.twist.angular.z = u[1];
    cmd->publish(m);
    history[history_index++ % history.size()] = {steady(), u};
  }
  void measure_actual(const geometry_msgs::msg::Twist &m) {
    std::lock_guard<std::mutex> l(mutex);
    input.actual_time = steady();
    input.actual = {m.linear.x, m.angular.z};
  }
  void odometry(const nav_msgs::msg::Odometry &m) {
    std::lock_guard<std::mutex> l(mutex);
    double s = stamp(m.header.stamp), now = epoch();
    try {
      double h = yaw(m.pose.pose.orientation);
      auto &p = m.pose.pose.position;
      auto &t = m.twist.twist;
      if (m.header.frame_id != cfg.frame || m.child_frame_id != cfg.base ||
          !finite(std::array<double, 5>{p.x, p.y, h, t.linear.x, t.angular.z}) || s <= input.os ||
          s <= 0 || now - s > cfg.c.timeout || now - s < -cfg.c.future)
        throw std::invalid_argument("odom");
      bool repaired = false;
      input.w_checked = checked_rate(input.os, input.pose[2], s, h, t.angular.z, input.is,
                                     input.imu, cfg.c.max_w, repaired);
      input.repairs += repaired;
      input.pose = {p.x, p.y, h};
      input.v = t.linear.x;
      input.fv = vf.update(input.v, s);
      input.w = t.angular.z;
      input.os = s;
      input.orecv = steady();
      input.valid = input.is > 0;
      input.bad = 0;
    } catch (...) {
      input.bad = SENSOR;
      invalid.store(SENSOR);
    }
  }
  void inertial(const sensor_msgs::msg::Imu &m) {
    std::lock_guard<std::mutex> l(mutex);
    double s = stamp(m.header.stamp), now = epoch();
    if (m.header.frame_id != cfg.imu || m.angular_velocity_covariance[0] < 0 ||
        !std::isfinite(m.angular_velocity.z) || s <= input.is || s <= 0 ||
        now - s > cfg.c.timeout || now - s < -cfg.c.future) {
      input.bad = SENSOR;
      invalid.store(SENSOR);
      return;
    }
    input.imu = m.angular_velocity.z;
    input.fw = wf.update(input.imu, s);
    input.is = s;
    input.irecv = steady();
    input.valid = input.os > 0;
    input.bad = 0;
  }
  void graph() {
    bool ok = count_publishers("odom") == 1 && count_publishers("imu") == 1 &&
              count_publishers("tracking_cmd_vel") == 1 && count_publishers("cmd_vel") == 1 &&
              cmd->get_subscription_count() > 0;
    bool external = false;
    for (const auto &e : get_subscriptions_info_by_topic("cmd_vel")) {
      if (e.topic_type() ==
              (cfg.stamped ? "geometry_msgs/msg/TwistStamped" : "geometry_msgs/msg/Twist") &&
          (e.node_name() != get_name() || e.node_namespace() != get_namespace()))
        external = true;
    }
    std::lock_guard<std::mutex> l(mutex);
    input.graph = ok && external;
    input.graph_time = steady();
  }
  void io() {
    Record r;
    int last_state = visible_state.load();
    while (output.pop(r)) {
      int state = static_cast<int>(r[STATE]);
      visible_state.store(state);
      double age = steady() - r[STEADY];
      // Never turn an old computation into a fresh command.
      if (age <= .10) {
        V2 u{r[UV], r[UW]};
        if (forced_zero)
          u = {};
        send(u, r[EPOCH]);
        r[COMMAND_PUBLISHED] = 1;
      } // no publication if stale: independent guard expires
      r[PUBLISH_DELAY] = steady() - r[STEADY];
      Wire message;
      message.data.assign(r.begin(), r.end());
      telemetry->publish(message);
      if (state != last_state) {
        RCLCPP_INFO(get_logger(), "%s | %s", state_name(state),
                    fault_name(static_cast<int>(r[FAULT_CODE])));
        last_state = state;
      }
      if (state == ARMING && !enable_sent && !forced_zero) {
        enable_sent = true;
        enable->async_send_request(std::make_shared<Trigger::Request>(),
                                   [this](rclcpp::Client<Trigger>::SharedFuture f) {
                                     std::lock_guard<std::mutex> l(mutex);
                                     try {
                                       input.guard_reply = f.get()->success ? 1 : -1;
                                     } catch (...) {
                                       input.guard_reply = -1;
                                     }
                                   });
      }
    }
    std::lock_guard<std::mutex> l(mutex);
    bool match = false;
    double t = steady();
    for (auto &h : history)
      if (t - h.first <= .2 && std::abs(h.second[0] - input.actual[0]) < 1e-7 &&
          std::abs(h.second[1] - input.actual[1]) < 1e-7)
        match = true;
    if (match)
      input.mismatch_since = 0;
    else if (input.mismatch_since == 0)
      input.mismatch_since = t;
  }
  void loop() {
    Cascade cascade(cfg.c);
    Path path(cfg.c);
    Input in;
    State state = IDLE;
    int fault = 0;
    uint64_t seen = 0, seq = 0;
    double begin = 0, arm = 0, previous = steady(), previous_epoch = epoch();
    V3 origin{};
    auto deadline = std::chrono::steady_clock::now();
    while (!quit.load()) {
      deadline += std::chrono::milliseconds(50);
      std::this_thread::sleep_until(deadline);
      double now = steady(), ep = epoch(), dt = now - previous, epoch_dt = ep - previous_epoch;
      previous = now;
      previous_epoch = ep;
      {
        std::unique_lock<std::mutex> l(mutex, std::try_to_lock);
        if (l.owns_lock())
          in = input;
      }
      auto halt = [&](int why) {
        state = FAULT;
        fault = why;
        cascade.reset();
      };
      Record r{};
      Result result;
      Ref ref{};
      double elapsed = begin ? now - begin : 0;
      try {
        if (stop_requested.exchange(false)) {
          if (state != FAULT && state != DONE)
            state = STOPPED;
          cascade.reset();
        }
        if (in.request != seen) {
          seen = in.request;
          if (state == IDLE || state == STOPPED) {
            state = ARMING;
            arm = now;
            fault = 0;
          }
        }
        if (state == ARMING || state == RUNNING) {
          if (invalid.load())
            halt(invalid.load());
          else if (dt <= 0 || dt > cfg.c.max_gap)
            halt(LOOP);
          else if (std::abs(dt - epoch_dt) > .1)
            halt(CLOCK);
          else if (!fresh(in, now, ep, cfg.c))
            halt(TIMEOUT);
          else if (!in.graph || now - in.graph_time > 2)
            halt(GRAPH);
          else if (cfg.recording && (!in.recorder_ok || now - in.recorder_time > 2))
            halt(RECORDER);
        }
        if (state == ARMING) {
          if (now - arm > 2 || in.guard_reply < 0)
            halt(GUARD);
          else if (in.guard_reply > 0) {
            if (std::abs(in.v) > .01 || std::abs(in.w_checked) > .05 || std::abs(in.imu) > .05)
              halt(SENSOR);
            else {
              origin = in.pose;
              path = Path(cfg.c, origin);
              cascade.reset();
              begin = now;
              elapsed = 0;
              state = RUNNING;
            }
          }
        }
        if (state == RUNNING) {
          ref = path.reference(elapsed);
          auto e = errors(in.pose, ref);
          if (std::hypot(e[0], e[1]) > cfg.c.max_position || std::abs(e[2]) > cfg.c.max_heading ||
              std::hypot(in.pose[0] - origin[0], in.pose[1] - origin[1]) > cfg.c.max_distance ||
              std::abs(in.v) > cfg.c.max_v || std::abs(in.w_checked) > cfg.c.max_w ||
              std::abs(in.imu) > cfg.c.max_w)
            halt(LIMIT);
          else if (elapsed > .3 && (now - in.actual_time > cfg.c.timeout ||
                                    (in.mismatch_since > 0 && now - in.mismatch_since > .5)))
            halt(GUARD);
          else if (elapsed >= path.duration + cfg.c.settle) {
            state = DONE;
            cascade.reset();
          } else {
            result = cascade.step(in.pose, {in.fv, in.fw}, ref, dt);
            inject(result, elapsed, path.duration, cfg.c.disturbance);
            if (!envelope(result.command))
              halt(LIMIT);
          }
        }
      } catch (...) {
        halt(COMPUTE);
      }
      if (state != RUNNING)
        result.command = {};
      r[SEQ] = ++seq;
      r[STATE] = state;
      r[FAULT_CODE] = fault;
      r[EPOCH] = ep;
      r[STEADY] = now;
      r[ELAPSED] = elapsed;
      r[DT] = dt;
      for (int j = 0; j < 3; ++j) {
        r[X + j] = in.pose[j];
        r[E1 + j] = result.e[j];
        r[ORIGIN_X + j] = origin[j];
      }
      for (int j = 0; j < 7; ++j)
        r[RX + j] = ref[j];
      r[VRAW] = in.v;
      r[WIMU] = in.imu;
      r[WODOM] = in.w;
      r[VCHECKED_W] = in.w_checked;
      r[VFILTER] = in.fv;
      r[WFILTER] = in.fw;
      for (int j = 0; j < 2; ++j) {
        r[VC + j] = result.target[j];
        r[DVC + j] = result.rate[j];
        r[EV + j] = result.velocity_error[j];
        r[AV + j] = result.acc[j];
        r[AEV + j] = result.effective[j];
        r[ZV + j] = result.z[j];
        r[UNV + j] = result.nominal[j];
        r[UV + j] = result.command[j];
        r[DREQV + j] = result.dist_requested[j];
        r[DAPV + j] = result.dist_applied[j];
        r[DAMP_V + j] = result.damping[j];
        r[ROBUST_V + j] = result.robust[j];
        r[RAW_V + j] = result.raw[j];
        r[RAW_DV + j] = result.raw_rate[j];
        r[QDIST_V + j] =
            (std::trunc(100 * result.command[j]) - std::trunc(100 * result.nominal[j])) / 100;
      }
      r[ACTUAL_V] = in.actual[0];
      r[ACTUAL_W] = in.actual[1];
      r[ACTUAL_RECEIPT] = in.actual_time;
      r[LIMITED] = result.limited;
      r[DIST_LIMITED] = result.dist_limited;
      r[ODOM_STAMP] = in.os;
      r[IMU_STAMP] = in.is;
      r[DURATION] = path.duration;
      r[REPAIRS] = static_cast<double>(in.repairs);
      r[QUEUE_DROPS] = static_cast<double>(drops);
      r[RECEIPT_AGE_V] = now - in.orecv;
      r[RECEIPT_AGE_W] = now - in.irecv;
      r[COMPUTE_S] = steady() - now;
      if (!output.push(r)) {
        ++drops;
        halt(QUEUE);
      }
      // No catch-up burst after a scheduling interruption.
      if (steady() - now > .05 ||
          std::chrono::steady_clock::now() > deadline + std::chrono::milliseconds(50))
        deadline = std::chrono::steady_clock::now();
    }
  }

public:
  Controller() : Node("burger_controller"), cfg(*this), vf(cfg.c.filter[0]), wf(cfg.c.filter[1]) {
    cmd = create_publisher<geometry_msgs::msg::TwistStamped>("tracking_cmd_vel", rclcpp::QoS(1));
    telemetry = create_publisher<Wire>("burger/telemetry", rclcpp::QoS(1).best_effort());
    odom = create_subscription<nav_msgs::msg::Odometry>(
        "odom", rclcpp::SensorDataQoS(),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr m) { odometry(*m); });
    imu = create_subscription<sensor_msgs::msg::Imu>(
        "imu", rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::Imu::ConstSharedPtr m) { inertial(*m); });
    if (cfg.stamped)
      actual_stamped = create_subscription<geometry_msgs::msg::TwistStamped>(
          "cmd_vel", 10,
          [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr m) { measure_actual(m->twist); });
    else
      actual = create_subscription<geometry_msgs::msg::Twist>(
          "cmd_vel", 10,
          [this](geometry_msgs::msg::Twist::ConstSharedPtr m) { measure_actual(*m); });
    recorder = create_subscription<std_msgs::msg::Bool>(
        "burger/recorder_ready", rclcpp::QoS(1).best_effort(),
        [this](std_msgs::msg::Bool::ConstSharedPtr m) {
          std::lock_guard<std::mutex> l(mutex);
          input.recorder_ok = m->data;
          input.recorder_time = steady();
        });
    enable = create_client<Trigger>("burger_guard/enable");
    disable = create_client<Trigger>("burger_guard/disable");
    start_service = create_service<Trigger>(
        "~/start", [this](std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> r) {
          std::lock_guard<std::mutex> l(mutex);
          if (!cfg.enabled) {
            r->message = "allow_motion=false : lancement de verification uniquement";
            return;
          }
          if (used) {
            r->message = "Une tentative par lancement";
            return;
          }
          if (!fresh(input, steady(), epoch(), cfg.c) || input.bad || !input.graph ||
              std::abs(input.v) > .01 || std::abs(input.w_checked) > .05 ||
              std::abs(input.imu) > .05 || !enable->service_is_ready() ||
              (cfg.recording && (!input.recorder_ok || steady() - input.recorder_time > 2))) {
            r->message = "Verifier mesures fraiches, immobilite, graphe, relais et enregistreur";
            return;
          }
          used = true;
          forced_zero = false;
          invalid.store(0);
          input.guard_reply = 0;
          ++input.request;
          r->success = true;
          r->message = "Demande acceptee ; attendre RUNNING";
        });
    stop_service = create_service<Trigger>(
        "~/stop", [this](std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> r) {
          forced_zero = true;
          stop_requested.store(true);
          send({}, epoch());
          if (disable->service_is_ready())
            disable->async_send_request(std::make_shared<Trigger::Request>());
          r->success = true;
          r->message = "Arret demande";
        });
    graph_timer = create_wall_timer(std::chrono::milliseconds(500), [this] { graph(); });
    io_timer = create_wall_timer(std::chrono::milliseconds(5), [this] { io(); });
    worker = std::thread([this] { loop(); });
  }
  ~Controller() {
    quit.store(true);
    if (worker.joinable())
      worker.join();
    if (rclcpp::ok())
      send({}, epoch());
  }
};
int main(int argc, char **argv) { return run_node<Controller>(argc, argv); }
