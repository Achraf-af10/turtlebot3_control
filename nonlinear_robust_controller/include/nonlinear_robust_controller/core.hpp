#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
namespace burger {
constexpr double pi = 3.14159265358979323846;
using V2 = std::array<double, 2>;
using V3 = std::array<double, 3>;
using Ref = std::array<double, 7>;
inline double clamp(double x, double lo, double hi) { return std::clamp(x, lo, hi); }
inline double wrap(double x) { return std::atan2(std::sin(x), std::cos(x)); }
inline double round12(double x) { return std::nearbyint(x * 1e12) / 1e12; }
template <class T> inline bool finite(const T &a) {
  for (double x : a)
    if (!std::isfinite(x))
      return false;
  return true;
}
struct Axis {
  double gain, T, delay, lo, hi, acc, cmd, slew;
};
struct Config {
  bool eight = false;
  int disturbance = 0;
  double speed = .05, radius = .4, a = .6, b = .3, ramp = 3, settle = 3;
  double k1 = .5, k2 = 8, k3 = 1;
  V2 lambda{1, 1.5}, rho{.006, .025}, phi{.015, .06}, filter{.10, .06};
  std::array<Axis, 2> axes{{{.9778083451, .0670879121, .0747534271, 0, .09, .05, .12, .10},
                            {.97181, .05108, .10750, -.45, .45, .30, .55, .60}}};
  double timeout = .3, future = .05, max_gap = .2, max_position = .35, max_heading = 1.2,
         max_distance = 1.5, max_v = .15, max_w = .7;
  double max_run = 300;
  void validate() const {
    const std::array<double, 24> v{
        speed,       radius,       a,         b,         ramp,   settle,  k1,
        k2,          k3,           lambda[0], lambda[1], rho[0], rho[1],  phi[0],
        phi[1],      filter[0],    filter[1], timeout,   future, max_gap, max_position,
        max_heading, max_distance, max_run};
    if (!finite(v) || !std::all_of(v.begin(), v.end(), [](double x) { return x > 0; }) ||
        disturbance < 0 || disturbance > 3 || !std::isfinite(max_v) || !std::isfinite(max_w) ||
        max_v <= 0 || max_w <= 0 || max_gap > .2)
      throw std::invalid_argument("configuration invalide");
    for (const auto &m : axes)
      if (!finite(std::array<double, 8>{m.gain, m.T, m.delay, m.lo, m.hi, m.acc, m.cmd, m.slew}) ||
          m.gain <= 0 || m.T <= 0 || m.delay < 0 || m.lo > 0 || m.hi <= 0 || m.lo >= m.hi ||
          m.acc <= 0 || m.cmd <= 0 || m.slew <= 0)
        throw std::invalid_argument("modele invalide");
  }
};
struct Path {
  Config c;
  V3 origin{};
  double rate, duration, rotation;
  explicit Path(const Config &cfg, V3 o = {}) : c(cfg), origin(o) {
    c.validate();
    rate = c.speed / (c.eight ? std::hypot(c.a, 2 * c.b) : c.radius);
    duration = 2 * pi / rate + c.ramp;
    rotation = o[2] - (c.eight ? std::atan2(2 * c.b, c.a) : 0);
    if (c.ramp >= 2 * pi / rate || duration + c.settle > c.max_run)
      throw std::invalid_argument("duree trajectoire invalide");
  }
  V3 phase(double t) const {
    if (t >= duration)
      return {2 * pi, 0, 0};
    if (t < 0 || !std::isfinite(t))
      throw std::invalid_argument("temps invalide");
    if (t < c.ramp) {
      double u = t / c.ramp;
      return {rate * c.ramp * (u * u * u - .5 * u * u * u * u), rate * (3 * u * u - 2 * u * u * u),
              rate / c.ramp * (6 * u - 6 * u * u)};
    }
    if (t > duration - c.ramp) {
      auto p = phase(duration - t);
      return {2 * pi - p[0], p[1], -p[2]};
    }
    return {rate * (t - c.ramp / 2), rate, 0};
  }
  Ref reference(double t) const {
    auto p = phase(t);
    double q = p[0], r = p[1], acc = p[2], x, y, h, v, w, av, aw;
    if (!c.eight) {
      x = c.radius * std::sin(q);
      y = c.radius * (1 - std::cos(q));
      h = q + rotation;
      v = c.radius * r;
      w = r;
      av = c.radius * acc;
      aw = acc;
    } else {
      x = c.a * std::sin(q);
      y = c.b * std::sin(2 * q);
      double dx = c.a * std::cos(q), dy = 2 * c.b * std::cos(2 * q), ddx = -c.a * std::sin(q),
             ddy = -4 * c.b * std::sin(2 * q), dddx = -c.a * std::cos(q),
             dddy = -8 * c.b * std::cos(2 * q), n2 = dx * dx + dy * dy, n = std::sqrt(n2),
             cross = dx * ddy - dy * ddx, dot = dx * ddx + dy * ddy, turn = cross / n2,
             tp = (dx * dddy - dy * dddx) / n2 - 2 * cross * dot / (n2 * n2);
      h = rotation + std::atan2(dy, dx);
      v = n * r;
      w = turn * r;
      av = dot / n * r * r + n * acc;
      aw = tp * r * r + turn * acc;
    }
    return {origin[0] + std::cos(rotation) * x - std::sin(rotation) * y,
            origin[1] + std::sin(rotation) * x + std::cos(rotation) * y,
            wrap(h),
            v,
            w,
            av,
            aw};
  }
};
inline V3 errors(V3 p, const Ref &r) {
  double dx = r[0] - p[0], dy = r[1] - p[1];
  return {std::cos(p[2]) * dx + std::sin(p[2]) * dy, -std::sin(p[2]) * dx + std::cos(p[2]) * dy,
          wrap(r[2] - p[2])};
}
inline bool envelope(V2 u) {
  return finite(u) && std::abs(u[0]) <= .1 + 1e-10 && std::abs(u[1]) <= .8 + 1e-10 &&
         std::max(std::abs(u[0] - .08 * u[1]), std::abs(u[0] + .08 * u[1])) <= .15 + 1e-10;
}
struct Result {
  V3 e{};
  V2 raw{}, raw_rate{}, target{}, rate{}, velocity_error{}, damping{}, robust{}, acc{}, effective{},
      z{}, nominal{}, command{}, dist_requested{}, dist_applied{};
  bool limited = false, dist_limited = false;
};
struct Cascade {
  Config c;
  V2 z{}, last{};
  explicit Cascade(Config cfg) : c(cfg) { c.validate(); }
  void reset() {
    z = {};
    last = {};
  }
  Result step(V3 pose, V2 measured, const Ref &r, double dt) {
    if (!finite(pose) || !finite(measured) || !finite(r) || !std::isfinite(dt) || dt <= 0 ||
        dt > .2)
      throw std::invalid_argument("entree cascade invalide");
    Result o;
    o.e = errors(pose, r);
    auto e = o.e;
    double de1 = -measured[0] + measured[1] * e[1] + r[3] * std::cos(e[2]),
           de2 = -measured[1] * e[0] + r[3] * std::sin(e[2]), de3 = r[4] - measured[1];
    o.raw = {r[3] * std::cos(e[2]) + c.k1 * e[0],
             r[4] + c.k2 * r[3] * e[1] + c.k3 * std::sin(e[2])};
    o.raw_rate = {r[5] * std::cos(e[2]) - r[3] * std::sin(e[2]) * de3 + c.k1 * de1,
                  r[6] + c.k2 * (r[5] * e[1] + r[3] * de2) + c.k3 * std::cos(e[2]) * de3};
    for (int i = 0; i < 2; ++i) {
      const auto &m = c.axes[i];
      double value = o.raw[i], slope = o.raw_rate[i];
      o.target[i] = clamp(value, m.lo, m.hi);
      o.rate[i] = (value < m.lo || value > m.hi || (value <= m.lo && slope < 0) ||
                   (value >= m.hi && slope > 0))
                      ? 0
                      : slope;
      o.velocity_error[i] = measured[i] - o.target[i];
      o.damping[i] = -c.lambda[i] * o.velocity_error[i];
      o.robust[i] = -c.rho[i] * clamp(o.velocity_error[i] / c.phi[i], -1, 1);
      o.acc[i] = o.rate[i] + o.damping[i] + o.robust[i];
      double prev = z[i];
      z[i] = clamp(prev + dt * clamp(o.acc[i], -m.acc, m.acc), m.lo, m.hi);
      o.effective[i] = (z[i] - prev) / dt;
      double raw = (z[i] + m.T * o.effective[i]) / m.gain;
      last[i] =
          round12(clamp(clamp(raw, -m.cmd, m.cmd), last[i] - m.slew * dt, last[i] + m.slew * dt));
      o.limited |= o.target[i] != value || std::abs(o.acc[i] - o.effective[i]) > 1e-8 ||
                   std::abs(raw - last[i]) > 1e-8;
    }
    if (!finite(o.raw) || !finite(o.raw_rate) || !finite(o.acc) || !finite(last))
      throw std::invalid_argument("calcul non fini");
    o.z = z;
    o.command = o.nominal = last;
    return o;
  }
};
inline void inject(Result &o, double t, double duration, int mode) {
  auto smooth = [](double x) {
    x = clamp(x, 0, 1);
    return x * x * (3 - 2 * x);
  };
  double env = smooth((t - 5) / 3) * smooth((duration - t) / 3), phase = std::max(0., t - 5);
  if (!envelope(o.command) || mode < 0 || mode > 3)
    throw std::invalid_argument("injection invalide");
  double dv = (mode == 1 || mode == 3) ? env * .003 * std::sin(2 * pi * phase / 8) : 0,
         dw = (mode == 2 || mode == 3) ? env * .02 * std::sin(2 * pi * phase / 11) : 0, scale = 1,
         v = o.command[0], w = o.command[1];
  std::array<double, 4> base{v, w, v - .08 * w, v + .08 * w},
      delta{dv, dw, dv - .08 * dw, dv + .08 * dw}, limit{.1, .8, .15, .15};
  for (int i = 0; i < 4; ++i) {
    if (delta[i] > 0)
      scale = std::min(scale, (limit[i] - base[i]) / delta[i]);
    else if (delta[i] < 0)
      scale = std::min(scale, (-limit[i] - base[i]) / delta[i]);
  }
  scale = std::max(0., scale);
  if (v >= 0 && dv < 0)
    scale = std::min(scale, v / -dv);
  o.dist_requested = {dv, dw};
  if (dv != 0 || dw != 0)
    o.command = {round12(v + scale * dv), round12(w + scale * dw)};
  o.dist_applied = {o.command[0] - v, o.command[1] - w};
  o.dist_limited = scale < 1 - 1e-9;
}
struct Filter {
  double tau, value = 0, stamp = 0;
  bool valid = false;
  explicit Filter(double t) : tau(t) {};
  double update(double x, double s) {
    if (!std::isfinite(x) || !std::isfinite(s) || (valid && s <= stamp))
      throw std::invalid_argument("horodatage filtre");
    value = valid ? value - std::expm1(-(s - stamp) / tau) * (x - value) : x;
    stamp = s;
    valid = true;
    return value;
  }
};
inline double checked_rate(double old_stamp, double old_yaw, double stamp, double yaw, double raw,
                           double imu_stamp, double imu, double limit, bool &repaired) {
  repaired = false;
  double dt = stamp - old_stamp;
  if (old_stamp <= 0 || std::abs(raw) <= limit || dt < .015 || dt > .10 ||
      std::abs(stamp - imu_stamp) > .075)
    return raw;
  double delta = wrap(yaw - old_yaw), rate = delta / dt;
  if (std::abs(std::abs(raw * dt - delta) - 2 * pi) < .002 && std::abs(rate) <= limit &&
      std::abs(imu) <= limit && std::abs(rate - imu) <= .20) {
    repaired = true;
    return rate;
  }
  return raw;
}
} // namespace burger
