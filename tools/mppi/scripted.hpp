#pragma once
#include "scene.hpp"

namespace bench {
// Exact integral of the evaluator's piecewise linear velocity commands.
inline Point scriptedPosition(const Json &m, double t) {
  Point p{m.at("x"), m.at("y")};
  t -= m.at("delay").get<double>();
  for (const auto &part : m.at("segments")) {
    if (t <= 0) break;
    double duration = part.at(0), dt = std::min(t, duration);
    const auto offset = [&](int i) {
      double start = part.at(i);
      return dt * (start + (part.at(i + 2).get<double>() - start) * dt / (2 * duration));
    };
    p.x += offset(1);
    p.y += offset(2);
    t -= dt;
  }
  return p;
}
}  // namespace bench
