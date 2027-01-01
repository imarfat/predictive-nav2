#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <optional>
#include <vector>
#include <nlohmann/json.hpp>

namespace bench {
using Json = nlohmann::json;
constexpr double radius = 0.24;  // Conservative envelope around base_footprint.
struct Point {
  double x, y;
};
struct Frame {
  double stamp;
  Point robot;
  double yaw;
  std::vector<Point> movers;
};

inline double distance(Point a, Point b) { return std::hypot(a.x - b.x, a.y - b.y); }

inline double wallGap(Point p, const Json &box) {
  const double dx = std::abs(p.x - box[0].get<double>()) - box[2].get<double>() / 2;
  const double dy = std::abs(p.y - box[1].get<double>()) - box[3].get<double>() / 2;
  return std::hypot(std::max(0., dx), std::max(0., dy)) + std::min(0., std::max(dx, dy)) - radius;
}

inline Point velocity(const Json &m, double elapsed) {
  // Optional benchmark segments: duration, initial vx/vy, final vx/vy.
  if (m.contains("segments")) {
    double t = elapsed - m.at("delay").get<double>();
    if (t < 0) return {0, 0};
    for (const auto &part : m.at("segments")) {
      const double duration = part.at(0);
      if (t < duration) {
        const double u = t / duration;
        return {(1 - u) * part.at(1).get<double>() + u * part.at(3).get<double>(),
                (1 - u) * part.at(2).get<double>() + u * part.at(4).get<double>()};
      }
      t -= duration;
    }
    return {0, 0};
  }
  const double dx = m["end_x"].get<double>() - m["x"].get<double>();
  const double dy = m["end_y"].get<double>() - m["y"].get<double>();
  const double scale = m["speed"].get<double>() / std::hypot(dx, dy);
  const double t = elapsed - m["delay"].get<double>();
  if (t < 0 || t * scale >= 1.) return {0, 0};
  return {dx * scale, dy * scale};
}

struct Metrics {
  std::optional<Frame> last;
  double path = 0, gap = std::numeric_limits<double>::infinity(), max_interval = 0;
  size_t frames = 0;
  std::vector<double> calls, recovery_times, displacement;

  void observe(const Frame &f, const Json &spec) {
    if (last && f.stamp <= last->stamp) return;
    if (last) {
      path += distance(last->robot, f.robot);
      max_interval = std::max(max_interval, f.stamp - last->stamp);
    }
    for (auto &wall : spec.at("walls")) gap = std::min(gap, wallGap(f.robot, wall));
    displacement.resize(f.movers.size());
    for (size_t i = 0; i < f.movers.size(); ++i) {
      auto &m = spec.at("movers").at(i);
      displacement[i] = std::max(displacement[i], distance(f.movers[i], {m["x"], m["y"]}));
      gap = std::min(gap, distance(f.robot, f.movers[i]) - radius - m["radius"].get<double>());
    }
    last = f;
    ++frames;
  }

  Json report(const std::string &status, double elapsed) const {
    Json out = {{"status", status},
                {"elapsed_s", elapsed},
                {"success", status == "success"},
                {"collision", gap <= 0},
                {"truth_samples", frames},
                {"max_truth_interval_s", max_interval},
                {"min_clearance_m", gap},
                {"path_length_m", path},
                {"recovery_times_s", recovery_times},
                {"mover_displacement_m", displacement},
                {"controller_calls", calls.size()},
                {"completion_s", status == "success" ? Json(elapsed) : Json(nullptr)}};
    if (!calls.empty()) {
      auto sorted = calls;
      std::sort(sorted.begin(), sorted.end());
      out["controller_mean_ms"] = std::accumulate(calls.begin(), calls.end(), 0.) / calls.size();
      out["controller_p95_ms"] =
          sorted.at(static_cast<size_t>(std::ceil(0.95 * sorted.size())) - 1);
      out["controller_max_ms"] = sorted.back();
      out["calls_over_50ms"] =
          std::count_if(calls.begin(), calls.end(), [](double t) { return t > 50; });
    }
    return out;
  }
};

inline std::string outcome(const Metrics &m, const Json &spec, double elapsed,
                           const std::string &action) {
  if (m.gap <= 0) return "collision";
  if (elapsed >= spec.at("timeout").get<double>()) return "timeout";
  if (action != "succeeded") return action;
  auto &g = spec.at("goal");
  if (!m.last) return "invalid";
  auto &f = *m.last;
  if (distance(f.robot, {g[0], g[1]}) > 0.30 ||
      std::abs(std::remainder(f.yaw - g[2].get<double>(), 2 * M_PI)) > 0.35)
    return "goal_miss";
  return "success";
}
}  // namespace bench
