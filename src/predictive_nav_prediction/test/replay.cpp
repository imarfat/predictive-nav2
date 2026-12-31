// Test-only sensor input. The estimator never sees scenario names or truth.
#include "predictive_nav_prediction/predictor.hpp"
#include "predictive_nav_tracking/tracker.hpp"
#include <algorithm>
#include <cmath>
#include <chrono>
#include <ctime>
#include <iomanip>
#include <iostream>
#include <string>

int main(int argc, char** argv) {
  if (argc != 2 && argc != 3) return 2;
  const auto delay = std::stoll(argv[1]);
  tracking::Tracker tracker;
  prediction::Config cfg;
  if (argc == 3) {
    if (std::string(argv[2]) != "fixed") return 2;
    cfg.adaptive_noise = false;
  }
  prediction::Predictor predictor(cfg);
  tracking::Scan scan;
  tracking::Pose pose;
  size_t n;
  double t;
  std::cout << std::setprecision(12);
  while (std::cin >> t) {
    if (!(std::cin >> pose.x >> pose.y >> pose.yaw >> scan.angle >> scan.step >> scan.min_range >>
          scan.max_range >> n) ||
        n > 100000)
      return 2;
    scan.ranges.resize(n);
    for (auto& r : scan.ranges)
      if (!(std::cin >> r)) return 2;
    std::vector<prediction::State> states;
    for (const auto& tr : tracker.update(t, tracking::detect(scan, pose, pose, {}))) {
      states.push_back({tr.id, tr.state.head<2>(), tr.state.tail<2>(), tr.covariance, tr.radius,
                        std::llround(tr.last_seen * 1e9), tr.last_seen < t});
    }
    const auto ns = std::llround(t * 1e9);
    const auto start = std::chrono::steady_clock::now();
    if (!predictor.update(ns, states)) return 2;
    auto paths = predictor.forecast(ns + delay);
    const auto us =
        std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start).count();
    std::cout << t << " " << us << " " << states.size() << " " << paths.size() << '\n';
    for (const auto& path : paths) {
      auto s = std::find_if(states.begin(), states.end(),
                            [&](const auto& a) { return a.id == path.id; });
      std::cout << path.id << " " << s->position.transpose() << " " << s->velocity.transpose()
                << " " << path.coasting << " " << path.observed << " " << path.radius;
      for (const auto& p : path.samples)
        std::cout << " " << p.stamp << " " << p.center.transpose() << " " << p.covariance(0, 0)
                  << " " << p.covariance(0, 1) << " " << p.covariance(1, 1);
      std::cout << '\n';
    }
  }
  return std::cin.eof() ? 0 : 2;
}
