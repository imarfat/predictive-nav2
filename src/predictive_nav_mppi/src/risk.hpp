#pragma once
#include <algorithm>
#include <cmath>
#include <predictive_nav_msgs/msg/obstacle_prediction_array.hpp>
#include <vector>

namespace predictive {
using Forecast = predictive_nav_msgs::msg::ObstaclePredictionArray;

using Stamp = builtin_interfaces::msg::Time;
inline int64_t ns(const Stamp &t) {
  return t.sec < 0 || t.nanosec >= 1000000000 ? -1 : int64_t(t.sec) * 1000000000 + t.nanosec;
}
struct Transform {
  double x = 0, y = 0, c = 1, s = 0;
};
struct Config {
  double radius = .24, weight = 60, decay = 1.5, max_delay = .15, max_age = .7, margin = .25;
};
struct Kernel {
  float x, y, a, b, d, peak;
  float operator()(float px, float py) const {
    float u = px - x, v = py - y;
    return peak * std::exp(-(u * (a * u + b * v) + d * v * v));
  }
};
struct Entry {
  Kernel kernel;
  size_t step;
  float clearance;
  uint64_t id = 0;
  bool coasting = false;
};
// Trigger only after one full planning horizon with less than one cell
// of translation. A clock jump starts a new window.
struct Stall {
  int64_t since = -1, last = -1;
  double x = 0, y = 0;
  bool update(int64_t now, double px, double py, double cell, int64_t window, bool constrained) {
    if (!constrained || since < 0 || now < last || now - last > window ||
        std::hypot(px - x, py - y) >= cell) {
      x = px;
      y = py;
      since = constrained ? now : -1;
    }
    last = now;
    return since >= 0 && now - since >= window;
  }
};

struct Batch {
  struct Pass {
    size_t step;
    float x, y, nx, ny, target, activation, heading, heading_weight;
    bool oncoming = false;
    float opening_x = 0, opening_y = 0, opening_weight = 0;
  };
  std::vector<Pass> passes;
  std::vector<size_t> track_ends;
  std::vector<Entry> entries;
  size_t steps = 0;
  double norm = 0;
  void reset(size_t n, double dt, const Config &cfg) {
    entries.clear();
    track_ends.clear();
    passes.clear();
    steps = n;
    norm = 0;
    for (size_t k = 1; k <= n; k++) norm += std::exp(-double(k) * dt / cfg.decay);
  }
  // Convolve exp(-||d||²/R²) with the full planar Gaussian.
  void append(size_t k, double dt, const Config &cfg, Transform tf, double radius, double x,
              double y, double xx = 0, double xy = 0, double yy = 0) {
    double r = radius + cfg.radius, h = r * r / 2;
    double c = tf.c, s = tf.s;
    double A = h + c * c * xx - 2 * c * s * xy + s * s * yy;
    double B = c * s * (xx - yy) + (c * c - s * s) * xy;
    double D = h + s * s * xx + 2 * c * s * xy + c * c * yy;
    double det = A * D - B * B;
    double peak = h / std::sqrt(det) * std::exp(-(k + 1.) * dt / cfg.decay);
    Kernel q{float(tf.x + c * x - s * y), float(tf.y + s * x + c * y),
             float(.5 * D / det),         float(-B / det),
             float(.5 * A / det),         float(peak)};
    if (std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.peak) && q.a > 0 && q.d > 0 &&
        std::isfinite(q.a + q.d) && 4. * q.a * q.d > double(q.b) * q.b)
      entries.push_back({q, k, float(r + cfg.margin)});
  }
  bool fresh(int64_t now, int64_t origin, int64_t source, int64_t seen, const Config &cfg) const {
    return seen >= 0 && seen <= source && source <= origin && origin <= now &&
           now - seen <= cfg.max_age * 1e9 && now - origin <= cfg.max_delay * 1e9;
  }
  void align(const Forecast &msg, int64_t now, double dt, const Config &cfg, Transform tf,
             bool gaussian) {
    auto origin = ns(msg.header.stamp);
    for (const auto &ob : msg.obstacles) {
      if (!(ob.radius > 0 && std::isfinite(ob.radius)) ||
          !fresh(now, origin, ns(msg.source_stamp), ns(ob.last_observation), cfg))
        continue;
      auto last = origin;
      bool valid = true;
      for (const auto &p : ob.samples) {
        const auto &v = p.covariance;
        if (ns(p.stamp) <= last || !std::isfinite(p.center.x) || !std::isfinite(p.center.y) ||
            !std::isfinite(v[0] + v[1] + v[2] + v[3]) || v[0] < 0 || v[3] < 0 ||
            std::abs(v[1] - v[2]) > 1e-8 || v[0] * v[3] < v[1] * v[1] - 1e-12) {
          valid = false;
          break;
        }
        last = ns(p.stamp);
      }
      if (!valid) continue;
      const auto begin = entries.size();
      size_t j = 0;
      for (size_t k = 0; k < steps; k++) {
        auto t = now + std::llround((k + 1.) * dt * 1e9);
        while (j < ob.samples.size() && ns(ob.samples[j].stamp) < t) ++j;
        if (j == ob.samples.size()) break;
        const auto &b = ob.samples[j];
        if (!j && ns(b.stamp) != t) continue;
        const auto &a = ob.samples[j ? j - 1 : j];
        double w = j ? double(t - ns(a.stamp)) / (ns(b.stamp) - ns(a.stamp)) : 1.;
        auto mix = [w](double u, double v) { return u + (v - u) * w; };
        auto cov = [&](int i) { return gaussian ? mix(a.covariance[i], b.covariance[i]) : 0.; };
        append(k, dt, cfg, tf, ob.radius, mix(a.center.x, b.center.x), mix(a.center.y, b.center.y),
               cov(0), cov(1), cov(3));
      }
      if (entries.size() > begin) {
        entries[begin].id = ob.id;
        entries[begin].coasting = ob.coasting;
        track_ends.push_back(entries.size());
      }
    }
  }

  // Project the robot onto the moving obstacle's line of travel. When the
  // robot can reach that corridor, prefer maintaining separation on its own
  // side. Break a symmetric encounter to the right of forward travel.
  void guide(float x, float y, float fx, float fy, float speed, float dt) {
    passes.clear();
    for (size_t i = 0; i < track_ends.size(); ++i) {
      const auto begin = i ? track_ends[i - 1] : 0;
      const auto end = track_ends[i];
      const auto &a = entries[begin], &b = entries[end - 1];
      float vx = b.kernel.x - a.kernel.x, vy = b.kernel.y - a.kernel.y;
      float length = std::hypot(vx, vy);
      // Ignore heading estimates from less than 10 cm of predicted motion.
      if (!std::isfinite(length) || length < .1f) continue;
      vx /= length;
      vy /= length;
      float dx = x - a.kernel.x, dy = y - a.kernel.y;
      float along = dx * vx + dy * vy;
      if (!(along > 0 && std::isfinite(along))) continue;
      float nx = -vy, ny = vx;
      float offset = dx * nx + dy * ny;
      float sign = offset < 0 ? -1 : 1;
      nx *= sign;
      ny *= sign;
      float opposing = std::clamp(-(vx * fx + vy * fy), 0.f, 1.f);
      // Nominal closing distance over the covered horizon. Only this
      // directional hint uses the chord. Risk still uses every curved sample.
      float closing = length + opposing * speed * dt * (b.step - a.step);
      const float fraction = std::min(1.f, along / closing);
      const auto &p = entries[begin + size_t(std::round(fraction * (end - begin - 1)))];
      // Distance to the reachable segment on the current course.
      float u = p.kernel.x - x, v = p.kernel.y - y;
      float t = dt * (p.step + 1);
      float progress = std::clamp(u * fx + v * fy, 0.f, t * speed);
      float gap = std::hypot(u - fx * progress, v - fy * progress);
      float activation = std::clamp(2.f - gap / a.clearance, 0.f, 1.f);
      // If a crossing track could turn down our route within the horizon,
      // favor the trailing side of the crossing while there is room to steer.
      const float lateral = fx * vy - fy * vx;
      const float range = (a.kernel.x - x) * fx + (a.kernel.y - y) * fy;
      const float horizon = dt * (b.step + 1);
      if (std::abs(lateral) > .7f && along < length && range > 0) {
        const float reach = speed * horizon + length - along;
        const float conflict = std::clamp(1.f + (reach - range) / a.clearance, 0.f, 1.f);
        if (conflict > 0) {
          const float side = lateral > 0 ? -1.f : 1.f;
          // Score displacement by the projected crossing, rather than allowing
          // the optimizer to defer all steering to the end of its horizon.
          const auto k = size_t(std::round(b.step * along / length));
          passes.push_back({k, x, y, -fy * side, fx * side, a.clearance,
                            conflict * lateral * lateral, std::atan2(fx * side, -fy * side), 1.f});
        }
      }
      if (activation > 0)
        passes.push_back({p.step, p.kernel.x, p.kernel.y, nx, ny, a.clearance, activation,
                          std::atan2(-vy, -vx), opposing * opposing, opposing > .7f});
    }
  }
  // If the current cross-section has no passing room, look for a wider
  // section on the approach. Never reward progress beyond the opening.
  template <class Free>
  void openings(float x, float y, float fx, float fy, float reach, float cell, Free free) {
    for (auto &p : passes) {
      if (!p.oncoming) continue;
      const float shift = p.target - ((x - p.x) * p.nx + (y - p.y) * p.ny);
      if (shift <= 0 || free(x + shift * p.nx, y + shift * p.ny)) continue;
      // Look one buffer beyond the reachable segment so a slow-down
      // does not hide an upcoming opening just past the horizon.
      const float distance = std::min(reach + p.target, (p.x - x) * fx + (p.y - y) * fy + p.target);
      for (float d = cell; d <= distance; d += cell) {
        const float u = x + d * fx, v = y + d * fy;
        if (!free(u, v)) break;
        if (free(u + shift * p.nx, v + shift * p.ny)) {
          p.opening_x = x + std::min(d, reach) * fx;
          p.opening_y = y + std::min(d, reach) * fy;
          p.opening_weight = p.activation;
          break;
        }
      }
    }
  }

  void score(const float *x, const float *y, float *cost, size_t n, float weight,
             const float *yaw = nullptr) const {
    if (entries.empty() || !(norm > 0)) return;
    double scale = weight / norm;
    for (size_t i = 0; i < n; ++i, x += steps, y += steps) {
      // Retain expected exposure, but a short breach of the combined
      // footprint and buffer must not vanish in a long horizon average.
      float sum = 0, peak = 0;
      for (const auto &e : entries) {
        float u = x[e.step] - e.kernel.x, v = y[e.step] - e.kernel.y;
        float deficit = std::max(0.f, 1.f - (u * u + v * v) / (e.clearance * e.clearance));
        peak = std::max(peak, deficit);
        sum += e.kernel(x[e.step], y[e.step]);
      }
      // Score only kinematically sampled positions and orientations.
      float pass = 0;
      for (const auto &p : passes) {
        float sep = (x[p.step] - p.x) * p.nx + (y[p.step] - p.y) * p.ny;
        float deficit = std::max(0.f, 1 - sep / p.target);
        pass += p.activation * deficit * deficit;
        if (p.opening_weight > 0) {
          const float dx = p.opening_x - x[p.step], dy = p.opening_y - y[p.step];
          const float behind =
              std::max(0.f, (dx * std::cos(p.heading) + dy * std::sin(p.heading)) / p.target);
          pass += p.opening_weight * behind * behind;
        }
        if (yaw && p.heading_weight > 0)
          pass += .25f * p.heading_weight * p.activation *
                  (1 - std::cos(yaw[i * steps + p.step] - p.heading));
      }
      cost[i] += scale * sum + weight * (.5f * peak * peak + pass);
    }
  }
};

// Rolling two-dimensional costmap. Collapse time by max, sample with bilinear interpolation.
struct Grid {
  static constexpr int side = 81;
  static constexpr float resolution = .05f;
  float cells[side * side], left, bottom;
  void build(const Batch &batch, float x, float y) {
    left = x - 2;
    bottom = y - 2;
    std::fill_n(cells, side * side, 0.f);
    for (auto &e : batch.entries) {
      const auto &q = e.kernel;
      // Grid comparison uses the deterministic, isotropic footprint kernel.
      float col[side];
      for (int i = 0; i < side; i++) col[i] = q(left + i * resolution, q.y);
      for (int j = 0; j < side; j++) {
        float dy = bottom + j * resolution - q.y;
        float row = std::exp(-q.d * dy * dy);
        for (int i = 0; i < side; i++) {
          auto &cell = cells[j * side + i];
          cell = std::max(cell, row * col[i]);
        }
      }
    }
  }
  float at(float x, float y) const {
    float u = (x - left) / resolution, v = (y - bottom) / resolution;
    if (!(u >= 0 && v >= 0 && u < side - 1 && v < side - 1)) return 0;
    int i = int(u), j = int(v);
    u -= i;
    v -= j;
    auto p = cells + j * side + i;
    return (1 - v) * ((1 - u) * p[0] + u * p[1]) + v * ((1 - u) * p[side] + u * p[side + 1]);
  }
  void score(const Batch &batch, const float *x, const float *y, float *cost, size_t n,
             float weight) const {
    for (size_t i = 0; i < n; i++) {
      float sum = 0;
      for (size_t k = 0; k < batch.steps; k++) sum += at(*x++, *y++);
      cost[i] += weight * sum / batch.steps;
    }
  }
};
}  // namespace predictive
