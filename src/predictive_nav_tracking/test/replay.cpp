// Test-only sensor stream. No scene, map, truth or object metadata is accepted.
#include "predictive_nav_tracking/tracker.hpp"
#include <chrono>
#include <ctime>
#include <iomanip>
#include <iostream>

double cpu_us() {
  timespec t;
  clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &t);
  return t.tv_sec * 1e6 + t.tv_nsec / 1e3;
}

int main() {
  using namespace tracking;
  using Clock = std::chrono::steady_clock;
  Tracker tracker;
  Scan scan;
  Pose p;
  size_t n;
  double t;
  std::cout << std::setprecision(12);
  while (std::cin >> t) {
    if (!(std::cin >> p.x >> p.y >> p.yaw >> scan.angle >> scan.step >> scan.min_range >>
          scan.max_range >> n) ||
        n > 100000)
      return 2;
    scan.ranges.resize(n);
    for (auto &r : scan.ranges)
      if (!(std::cin >> r)) return 2;
    double start_cpu = cpu_us();
    auto start = Clock::now();
    auto ds = detect(scan, p, p, {});
    auto ts = tracker.update(t, ds);
    auto us = std::chrono::duration<double, std::micro>(Clock::now() - start).count();
    double cpu = cpu_us() - start_cpu;
    std::cout << us << " " << cpu << " " << ds.size();
    for (const auto &tr : ts)
      std::cout << " " << tr.id << " " << tr.state.transpose() << " " << tr.radius << " "
                << (tr.last_seen < t) << " " << tr.covariance(0, 0) << " " << tr.covariance(1, 1)
                << " " << tr.covariance(2, 2) << " " << tr.covariance(3, 3);
    std::cout << "\n";
  }
  return std::cin.eof() ? 0 : 2;
}
