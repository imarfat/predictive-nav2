#pragma once
#include "metrics.hpp"
#include <sensor_msgs/msg/laser_scan.hpp>

namespace bench {
// Scripted movers in the test fixture follow the same delay and speed as the SDF.
inline Frame scene(const Json &spec, double t, Point base, double yaw) {
  Frame f{t, base, yaw, {}};
  for (const auto &m : spec.at("movers")) {
    Point from{m["x"], m["y"]}, to{m["end_x"], m["end_y"]};
    const auto fraction = std::clamp((t - m["delay"].get<double>()) * m["speed"].get<double>() /
                                         distance(from, to), 0., 1.);
    f.movers.push_back({from.x + fraction * (to.x - from.x),
                        from.y + fraction * (to.y - from.y)});
  }
  return f;
}

// Nearest return only. Keep occlusion and laser offset, omit rendering and noise.
inline sensor_msgs::msg::LaserScan rays(const Json &spec, const Frame &f, Point origin) {
  sensor_msgs::msg::LaserScan s;
  s.range_min = 0.00001;
  s.range_max = 20;
  s.angle_max = 6.28;
  s.angle_increment = s.angle_max / 359;
  for (int i = 0; i < 360; ++i) {
    double a = f.yaw + i * s.angle_increment;
    double x = std::cos(a), y = std::sin(a), r = s.range_max;
    for (const auto &wall : spec["walls"]) {
      double dx = wall[0].get<double>() - origin.x, dy = wall[1].get<double>() - origin.y;
      double w = wall[2].get<double>() / 2, h = wall[3].get<double>() / 2;
      if ((x == 0 && std::abs(dx) >= w) || (y == 0 && std::abs(dy) >= h)) continue;
      auto near = std::max((dx - std::copysign(w, x)) / x, (dy - std::copysign(h, y)) / y);
      auto far = std::min((dx + std::copysign(w, x)) / x, (dy + std::copysign(h, y)) / y);
      if (near > 0 && near <= far) r = std::min(r, near);
    }
    for (size_t j = 0; j < f.movers.size(); ++j) {
      double dx = f.movers[j].x - origin.x, dy = f.movers[j].y - origin.y;
      double radius = spec["movers"][j]["radius"];
      double projection = dx * x + dy * y, side = dx * y - dy * x;
      if (projection > 0 && std::abs(side) < radius)
        r = std::min(r, projection - std::sqrt(radius * radius - side * side));
    }
    s.ranges.push_back(r);
  }
  return s;
}
}  // namespace bench
