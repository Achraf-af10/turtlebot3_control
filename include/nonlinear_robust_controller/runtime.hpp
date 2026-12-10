#pragma once
#include "core.hpp"
#include <atomic>
#include <chrono>
#include <cstdint>
namespace burger {
inline double steady() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
inline double epoch() {
  return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}
// Single producer, single consumer; neither side waits for the other.
template <class T, size_t N> class Ring {
  std::array<T, N> data{};
  std::atomic<size_t> head{0}, tail{0};

public:
  bool push(const T &x) {
    auto h = head.load(std::memory_order_relaxed), next = (h + 1) % N;
    if (next == tail.load(std::memory_order_acquire))
      return false;
    data[h] = x;
    head.store(next, std::memory_order_release);
    return true;
  }
  bool pop(T &x) {
    auto t = tail.load(std::memory_order_relaxed);
    if (t == head.load(std::memory_order_acquire))
      return false;
    x = data[t];
    tail.store((t + 1) % N, std::memory_order_release);
    return true;
  }
};
enum State { IDLE = 0, ARMING = 1, RUNNING = 2, DONE = 3, STOPPED = 4, FAULT = 5 };
enum Fault {
  OK = 0,
  SENSOR = 1,
  TIMEOUT = 2,
  LOOP = 3,
  CLOCK = 4,
  GRAPH = 5,
  LIMIT = 6,
  GUARD = 7,
  QUEUE = 8,
  COMPUTE = 9,
  RECORDER = 10
};
inline const char *state_name(int s) {
  constexpr const char *n[] = {"IDLE", "ARMING", "RUNNING", "DONE", "STOPPED", "FAULT"};
  return s >= 0 && s <= 5 ? n[s] : "INVALID";
}
inline const char *fault_name(int s) {
  constexpr const char *n[] = {"aucun",
                               "mesure invalide",
                               "mesure perimee",
                               "retard boucle",
                               "horloge modifiee",
                               "graphe ROS incompatible",
                               "limite depassee",
                               "relais non actif/incoherent",
                               "file de sortie saturee",
                               "calcul invalide",
                               "enregistreur absent/defaillant"};
  return s >= 0 && s <= 10 ? n[s] : "inconnu";
}
// Version 1, all angles rad. Times in seconds, positions metres. Fixed-size wire layout.
enum Field {
  SEQ = 0,
  STATE,
  FAULT_CODE,
  EPOCH,
  STEADY,
  ELAPSED,
  DT,
  COMPUTE_S,
  X,
  Y,
  YAW,
  RX,
  RY,
  RYAW,
  RV,
  RW,
  RA,
  RALPHA,
  E1,
  E2,
  E3,
  VRAW,
  WIMU,
  WODOM,
  VCHECKED_W,
  VFILTER,
  WFILTER,
  VC,
  WC,
  DVC,
  DWC,
  EV,
  EW,
  AV,
  AW,
  AEV,
  AEW,
  ZV,
  ZW,
  UNV,
  UNW,
  UV,
  UW,
  DREQV,
  DREQW,
  DAPV,
  DAPW,
  LIMITED,
  DIST_LIMITED,
  ODOM_STAMP,
  IMU_STAMP,
  ORIGIN_X,
  ORIGIN_Y,
  ORIGIN_YAW,
  DURATION,
  REPAIRS,
  QUEUE_DROPS,
  PUBLISH_DELAY,
  RECEIPT_AGE_V,
  RECEIPT_AGE_W,
  DAMP_V,
  DAMP_W,
  ROBUST_V,
  ROBUST_W,
  RAW_V,
  RAW_W,
  RAW_DV,
  RAW_DW,
  QDIST_V,
  QDIST_W,
  ACTUAL_V,
  ACTUAL_W,
  ACTUAL_RECEIPT,
  COMMAND_PUBLISHED,
  FIELD_COUNT
};
using Record = std::array<double, FIELD_COUNT>;
struct Input {
  V3 pose{};
  double fv = 0, fw = 0, v = 0, w = 0, w_checked = 0, imu = 0, os = 0, is = 0, orecv = 0, irecv = 0;
  uint64_t repairs = 0;
  bool graph = false, valid = false;
  int bad = 0;
  double graph_time = 0, recorder_time = 0;
  bool recorder_ok = false;
  uint64_t request = 0;
  int guard_reply = 0;
  double mismatch_since = 0;
  double actual_time = 0;
  V2 actual{};
};
inline bool fresh(const Input &i, double t, double e, const Config &c) {
  return i.valid && i.os > 0 && i.is > 0 && t >= i.orecv && t - i.orecv <= c.timeout &&
         t >= i.irecv && t - i.irecv <= c.timeout && e - i.os >= -c.future &&
         e - i.os <= c.timeout && e - i.is >= -c.future && e - i.is <= c.timeout;
}
inline const char *columns() {
  return "seq,state,fault,epoch,steady,elapsed,dt,compute_s,x,y,yaw,rx,ry,ryaw,rv,rw,ra,ralpha,e1,"
         "e2,e3,vraw,wimu,wodom,w_checked,vfiltered,wfiltered,vc,wc,dvc,dwc,ev,ew,av,aw,aev,aew,zv,"
         "zw,nominal_v,nominal_w,command_v,command_w,dist_requested_v,dist_requested_w,dist_"
         "applied_v,dist_applied_w,limited,dist_limited,odom_stamp,imu_stamp,origin_x,origin_y,"
         "origin_yaw,duration,repairs,queue_drops,publish_delay,odom_receipt_age,imu_receipt_age,"
         "damping_v,damping_w,robust_v,robust_w,raw_vc,raw_wc,raw_dvc,raw_dwc,quantized_dist_v_"
         "estimate,quantized_dist_w_estimate,actual_v,actual_w,actual_receipt,command_published";
}
} // namespace burger
