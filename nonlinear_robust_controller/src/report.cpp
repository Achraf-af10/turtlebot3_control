#include "nonlinear_robust_controller/runtime.hpp"
#include <cctype>
#include <cerrno>
#include <clocale>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <vector>
using namespace burger;
// strtod accepts finite subnormals even when libc sets ERANGE; stod throws.
// Overflow, NaN, infinity, empty cells and trailing junk remain errors.
double parse_number(const std::string &cell, size_t line, size_t column) {
  errno = 0;
  char *end = nullptr;
  const char *begin = cell.c_str();
  double value = std::strtod(begin, &end);
  bool consumed = end != begin;
  while (*end && std::isspace(static_cast<unsigned char>(*end)))
    ++end;
  if (!consumed || end != begin + cell.size() || !std::isfinite(value) ||
      (errno != 0 && errno != ERANGE))
    throw std::runtime_error("Valeur numerique invalide ligne " + std::to_string(line) +
                             ", colonne " + std::to_string(column) + " : [" + cell.substr(0, 80) +
                             "]");
  return value;
}
int main(int argc, char **argv) {
  if (argc != 2) {
    std::cerr << "Usage: burger_report DOSSIER_RESULTAT\n";
    return 2;
  }
  std::setlocale(LC_NUMERIC, "C");
  try {
    std::ifstream f(std::filesystem::path(argv[1]) / "telemetry.csv");
    if (!f)
      throw std::runtime_error("telemetry.csv introuvable");
    std::string line;
    std::getline(f, line);
    if (!line.empty() && line.back() == '\r')
      line.pop_back();
    if (line != columns())
      throw std::runtime_error("schema CSV inconnu");
    double weight = 0, pos = 0, head = 0, ev = 0, ew = 0, pmax = 0, hmax = 0, gap = 0, compute = 0,
           pub = 0, finalp = 0, finalh = 0, limited = 0, distlimited = 0, dv2 = 0, dw2 = 0;
    uint64_t n = 0, missing = 0, unpublished = 0;
    double previous = 0, last_state = 0, last_fault = 0, drops = 0;
    std::vector<double> intervals;
    size_t line_number = 1;
    while (std::getline(f, line)) {
      ++line_number;
      if (!line.empty() && line.back() == '\r')
        line.pop_back();
      if (!line.empty() && line.back() == ',')
        throw std::runtime_error("Champ vide en fin de ligne " + std::to_string(line_number));
      std::stringstream ss(line);
      std::string cell;
      Record r{};
      size_t i = 0;
      while (std::getline(ss, cell, ',')) {
        if (i >= r.size())
          throw std::runtime_error("Ligne trop longue : " + std::to_string(line_number));
        r[i] = parse_number(cell, line_number, i + 1);
        ++i;
      }
      if (i != r.size() || !finite(r))
        throw std::runtime_error("Ligne invalide/incomplete : " + std::to_string(line_number));
      if (previous && r[SEQ] > previous + 1)
        missing += static_cast<uint64_t>(r[SEQ] - previous - 1);
      if (previous && r[SEQ] <= previous)
        throw std::runtime_error("sequence invalide");
      previous = r[SEQ];
      last_state = r[STATE];
      last_fault = r[FAULT_CODE];
      drops = std::max(drops, r[QUEUE_DROPS]);
      if (r[STATE] != RUNNING)
        continue;
      double dt = r[DT];
      if (dt <= 0)
        throw std::runtime_error("periode invalide");
      double p = std::hypot(r[E1], r[E2]), h = std::abs(r[E3]);
      weight += dt;
      pos += dt * p * p;
      head += dt * h * h;
      ev += dt * r[EV] * r[EV];
      ew += dt * r[EW] * r[EW];
      dv2 += dt * r[DAPV] * r[DAPV];
      dw2 += dt * r[DAPW] * r[DAPW];
      pmax = std::max(pmax, p);
      hmax = std::max(hmax, h);
      gap = std::max(gap, dt);
      compute = std::max(compute, r[COMPUTE_S]);
      pub = std::max(pub, r[PUBLISH_DELAY]);
      finalp = p;
      finalh = h;
      limited += r[LIMITED] != 0;
      distlimited += r[DIST_LIMITED] != 0;
      intervals.push_back(dt);
      unpublished += r[COMMAND_PUBLISHED] == 0;
      ++n;
    }
    if (!n)
      throw std::runtime_error("aucun suivi actif");
    std::ifstream status(std::filesystem::path(argv[1]) / "status.txt");
    bool logging_ok = false;
    while (std::getline(status, line))
      if (line == "logging_ok=1")
        logging_ok = true;
    std::sort(intervals.begin(), intervals.end());
    auto q = [&](double p) { return intervals[static_cast<size_t>(p * (intervals.size() - 1))]; };
    std::cout << std::setprecision(9) << "state=" << state_name(static_cast<int>(last_state))
              << "\nfault=" << fault_name(static_cast<int>(last_fault)) << "\nsamples=" << n
              << "\nposition_rmse_odom_m=" << std::sqrt(pos / weight)
              << "\nposition_max_odom_m=" << pmax
              << "\nheading_rmse_odom_rad=" << std::sqrt(head / weight)
              << "\nheading_max_odom_rad=" << hmax << "\nfinal_position_odom_m=" << finalp
              << "\nfinal_heading_odom_rad=" << finalh
              << "\ndynamic_v_rmse=" << std::sqrt(ev / weight)
              << "\ndynamic_w_rmse=" << std::sqrt(ew / weight)
              << "\nlimitation_fraction=" << limited / n
              << "\ndisturbance_limited_fraction=" << distlimited / n
              << "\ndisturbance_v_rms=" << std::sqrt(dv2 / weight)
              << "\ndisturbance_w_rms=" << std::sqrt(dw2 / weight) << "\nperiod_p50_s=" << q(.5)
              << "\nperiod_p95_s=" << q(.95) << "\nperiod_p99_s=" << q(.99)
              << "\nperiod_max_s=" << gap << "\ncompute_max_s=" << compute
              << "\ncompute_to_publish_max_s=" << pub << "\nmissing_records=" << missing
              << "\nproducer_drops=" << drops << "\ncommands_not_published=" << unpublished
              << "\nlogging_ok=" << logging_ok
              << "\ncomplete=" << (last_state == DONE && missing == 0 && drops == 0 && logging_ok)
              << "\nworld_accuracy_verified=false\ntorque_verified=false\n";
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
  return 0;
}
