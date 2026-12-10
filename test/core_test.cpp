#include "nonlinear_robust_controller/runtime.hpp"
#include <fstream>
#include <iostream>
#include <sstream>
#include <thread>
#include <vector>
using namespace burger;
void check(bool value, const char *message) {
  if (!value)
    throw std::runtime_error(message);
}
int main(int argc, char **argv) {
  try {
    Config c;
    c.eight = true;
    Cascade cascade(c);
    Path path(c);
    int current = -1;
    uint64_t rows = 0;
    double worst = 0;
    if (argc != 2)
      throw std::runtime_error("fixture path required");
    std::ifstream f(argv[1]);
    check(bool(f), "fixture missing");
    std::string line;
    while (std::getline(f, line)) {
      std::stringstream ss(line);
      std::string cell;
      std::vector<double> a;
      while (std::getline(ss, cell, ','))
        a.push_back(std::stod(cell));
      check(a.size() == 38, "fixture width");
      if (static_cast<int>(a[0]) != current) {
        current = static_cast<int>(a[0]);
        cascade.reset();
        path = Path(c, {a[4], a[5], a[6]});
      }
      Ref r{};
      std::copy_n(a.begin() + 12, 7, r.begin());
      auto generated = path.reference(a[2]);
      for (int i = 0; i < 7; ++i)
        check(std::abs(generated[i] - r[i]) < 1e-8, "reference mismatch");
      auto o = cascade.step({a[7], a[8], a[9]}, {a[10], a[11]}, r, a[3]);
      inject(o, a[2], path.duration, static_cast<int>(a[1]));
      std::vector<double> actual;
      for (double v : o.e)
        actual.push_back(v);
      for (auto pair :
           {o.target, o.rate, o.velocity_error, o.acc, o.effective, o.z, o.nominal, o.command})
        for (double v : pair)
          actual.push_back(v);
      check(actual.size() == a.size() - 19, "outputs width");
      for (size_t i = 0; i < actual.size(); ++i) {
        double err = std::abs(actual[i] - a[19 + i]);
        worst = std::max(worst, err);
        check(err < 1e-8, "Python/C++ mismatch");
      }
      ++rows;
    }
    check(rows == 11265, "incomplete fixtures");
    bool repaired = false;
    double w = checked_rate(1, -2.315237645302908, 1.05017709732055664, -2.3088555932044983,
                            -125.09291095527338, 1.05017709732055664, .144731, .7, repaired);
    check(repaired && std::abs(w - .12719054) < 1e-8, "wrap repair");
    checked_rate(1, 0, 1.05, .1, -123.66, 1.05, 2, .7, repaired);
    check(!repaired, "real overspeed must not be hidden");
    Filter filter(.1);
    filter.update(0, 1);
    check(std::abs(filter.update(1, 1.1) - (1 - std::exp(-1))) < 1e-12, "filter");
    bool rejected = false;
    try {
      filter.update(2, 1.1);
    } catch (...) {
      rejected = true;
    }
    check(rejected, "duplicate stamp");
    for (bool eight : {false, true}) {
      Config cfg;
      cfg.eight = eight;
      Path p(cfg);
      for (double t : {0., 1., 3., p.duration - 1, p.duration, p.duration + 2}) {
        auto r = p.reference(t);
        check(finite(r), "path finite");
      }
      auto end = p.reference(p.duration);
      check(std::hypot(end[0], end[1]) < 1e-10 && end[3] == 0 && end[4] == 0, "smooth stop");
    }
    Ring<uint64_t, 32> queue;
    std::thread producer([&] {
      for (uint64_t k = 0; k < 100000; ++k)
        while (!queue.push(k))
          std::this_thread::yield();
    });
    for (uint64_t k = 0; k < 100000; ++k) {
      uint64_t value = 0;
      while (!queue.pop(value))
        std::this_thread::yield();
      check(value == k, "SPSC ordering");
    }
    producer.join();
    std::cout << "PASS " << rows << " Python recorded steps, worst absolute difference " << worst
              << "; wrap, filters, endpoints, 100000 concurrent queue transfers\n";
  } catch (const std::exception &e) {
    std::cerr << "FAIL: " << e.what() << '\n';
    return 1;
  }
  return 0;
}
