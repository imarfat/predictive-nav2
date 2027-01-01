#pragma once
#include <limits>

#include "risk.hpp"

namespace predictive {
// A short-lived preference for a clear refuge. All coordinates stay in
// the local costmap frame. No velocity commands or costmap writes.
struct Encounter {
  struct Point {
    float x, y;
    Point operator+(Point b) const { return {x + b.x, y + b.y}; }
    Point operator-(Point b) const { return {x - b.x, y - b.y}; }
    Point operator*(float s) const { return {x * s, y * s}; }
    float dot(Point p) const { return x * p.x + y * p.y; }
    float length() const { return std::hypot(x, y); }
  };
  // Conservative stop-turn-drive estimate for a differential drive.
  // Used for preference only, never for integrating the MPPI samples.
  struct Motion {
    float accel = 0, brake = 0, omega = 0, alpha = 0;
    float yaw = 0, v = 0, w = 0;
    static float travel(float distance, float limit, float up, float down) {
      float inv = 1 / up + 1 / down;
      float peak = std::min(limit, std::sqrt(2 * distance / inv));
      return peak > 0 ? distance / peak + .5f * peak * inv : 0;
    }
    float duration(Point displacement, float speed, bool reverse = false) const {
      float dv = std::abs(v) / (v < 0 ? accel : brake);
      float dw = std::abs(w) / alpha;
      Point stop{.5f * v * dv * std::cos(yaw), .5f * v * dv * std::sin(yaw)};
      auto delta = displacement - stop;
      float heading = std::atan2(delta.y, delta.x) + (reverse ? float(M_PI) : 0);
      float turn = std::abs(std::remainder(heading - yaw - .5f * w * dw, 2 * float(M_PI)));
      return std::max(dv, dw) + travel(turn, omega, alpha, alpha) +
             travel(delta.length(), speed, accel, brake);
    }
    bool valid() const {
      return accel > 0 && brake > 0 && omega > 0 && alpha > 0 &&
             std::isfinite(accel + brake + omega + alpha) && std::isfinite(yaw) &&
             std::isfinite(v) && std::isfinite(w);
    }
  };
  Motion motion;
  // Search both sides for an inflated-map-clear displacement. The obstacle
  // must still be a buffered radius away when we finish the manoeuvre.
  template <class Clear>
  bool timedPass(const Batch &b, Point p, Point forward, Point side, float along, float closing,
                 float lateral, float drift, float buffer, float speed, float dt, float cell,
                 Clear clear, Point &target, float &duration) const {
    float horizon = b.steps * dt;
    duration = std::numeric_limits<float>::infinity();
    float meet = along / (closing + speed);
    for (float u = 0; u <= std::min(speed * horizon, meet * speed); u += cell) {
      float deadline = (along - u - buffer) / closing;
      if (deadline <= 0) break;
      float center = lateral + drift * (along - u) / closing;
      if (std::abs(center) >= buffer) continue;
      for (int sign : {-1, 1}) {
        // Project the circular clearance onto the lateral axis,
        // with one raster cell for rounding.
        float offset = center + sign * (buffer + cell) * std::hypot(1.f, drift / closing);
        auto move = forward * u + side * offset;
        float required = motion.duration(move, speed);
        if (required >= duration || required + dt > deadline || !clear(p, p + move)) continue;
        target = p + move;
        duration = required;
      }
    }
    return std::isfinite(duration);
  }
  bool lateral_hold = false;
  Point axis{}, corner{}, bay{};
  int64_t last = -1, started = 0;
  uint64_t id = 0;
  bool active = false;
  bool returning = false;
  // Once back in a refuge, retain the entrance direction through an
  // occlusion. Apply the rejoin preference only after a sustained stall.
  template <class Free>
  void resume(int64_t now, Point p, bool stalled, Free free, const float *x, const float *y,
              float *cost, size_t n, size_t steps, float scale, float weight) {
    if (!returning) return;
    if (now < last || now - last > int64_t(1e9) || now - started > int64_t(30e9) ||
        (p - corner).dot(axis) > 2 * scale || (p - bay).length() > 4 * scale) {
      returning = false;
      return;
    }
    last = now;
    if (!stalled) return;
    Point target = corner + axis * (2 * scale) + (bay - corner) * .2f;
    if (free(target)) guide(x, y, cost, n, steps, target, scale, weight);
  }

  template <class Free>
  bool update(const Batch &b, int64_t now, Point p, Point forward, float dt, float speed,
              float reverse, float cell, float buffer, Free free) {
    auto clear = [&](Point a, Point z) {
      const Point d = z - a;
      const int n = std::max(1, int(std::ceil(d.length() / cell)));
      for (int i = 1; i <= n; ++i)
        if (!free(a + d * (float(i) / n))) return false;
      return true;
    };
    const float horizon = b.steps * dt;
    if (now < last || now - last > 1e9 * horizon) active = returning = false;
    if (now - started > 1e9 * 8 * horizon) active = false;
    // Do not choose a refuge from one track in a crowd.
    if (b.track_ends.size() != 1 || !(reverse > 0 && cell > 0 && speed > 0 && buffer > 0)) {
      active = false;
      return false;
    }
    last = now;
    if (active) {
      if ((p - bay).length() < buffer) returning = true;
      size_t start = 0;
      for (auto end : b.track_ends) {
        auto &a = b.entries[start], &z = b.entries[end - 1];
        start = end;
        if (a.id != id) continue;
        Point q{a.kernel.x, a.kernel.y}, r{z.kernel.x, z.kernel.y};
        if ((r - q).dot(axis) < 0 && (q - corner).dot(axis) > -a.clearance && free(bay) &&
            (clear(p, bay) || (!lateral_hold && clear(p, corner) && clear(corner, bay))))
          return true;
      }
      active = false;
      return false;
    }
    // Require a stable oncoming chord and a constriction on both sides.
    // Look beyond the forecast only for a closing-time estimate.
    size_t start = 0;
    for (auto end : b.track_ends) {
      auto &a = b.entries[start], &z = b.entries[end - 1];
      start = end;
      const float span = (z.step - a.step) * dt;
      if (a.coasting || span < horizon * .5f) continue;
      Point q{a.kernel.x, a.kernel.y}, d{z.kernel.x - q.x, z.kernel.y - q.y};
      const float along = (q - p).dot(forward), approaching = -d.dot(forward) / span;
      const Point side{-forward.y, forward.x};
      if (!(approaching > 0) || d.length() < .1f || -d.dot(forward) < .95f * d.length() ||
          along < a.clearance)
        continue;
      float time = along / (speed + approaching);
      float offset = (q - p + d * (time / span)).dot(side);
      if (time > 3 * horizon || std::abs(offset) > a.clearance * .5f) continue;
      const bool timed = motion.valid();
      Point target;
      float required;
      if (timed &&
          timedPass(b, p, forward, side, along, approaching, (q - p).dot(side), d.dot(side) / span,
                    a.clearance, speed, dt, cell, clear, target, required)) {
        // Keep one buffered separation in reserve at nominal closing speed.
        if (time > required + a.clearance / (speed + approaching)) return false;
        axis = forward;
        corner = p + forward * ((target - p).dot(forward));
        bay = target;
        started = now;
        id = a.id;
        returning = false;
        lateral_hold = active = true;
        return true;
      }
      auto room = [&](Point c, int sign) {
        return clear(c, c + side * (offset + sign * a.clearance));
      };
      if (!timed && (room(p, 1) || room(p, -1))) continue;
      // Do not retreat if a nearby forward opening offers a pass.
      bool opening = false;
      for (float u = cell; !timed && u <= std::min(speed * time, speed * horizon + buffer);
           u += cell) {
        Point c = p + forward * u;
        if (!free(c)) break;
        if (room(c, 1) || room(c, -1)) {
          opening = true;
          break;
        }
      }
      if (opening) continue;
      // Verify the whole L-shaped approach. Prefer the side farther
      // from the projected obstacle line at the refuge.
      for (float back = cell; back <= 2 * horizon * reverse; back += cell) {
        Point c = p - forward * back;
        if (!free(c)) break;
        float lateral = (q - c + d * ((along + back) / (span * approaching))).dot(side);
        for (int sign : {1, -1}) {
          int s = sign * (lateral > 0 ? -1 : 1);
          Point target = c + side * (s * (a.clearance + buffer));
          if (!clear(c, target) || std::abs(s * (a.clearance + buffer) - lateral) < a.clearance)
            continue;
          if (timed) {
            // Clear the obstacle line by the deadline. The extra parking
            // depth can be covered while the obstacle passes.
            float shift = std::max(
                0.f, (a.clearance + cell) * std::hypot(1.f, d.dot(side) / (span * approaching)) +
                         s * lateral);
            if (shift > a.clearance + buffer) continue;
            float duration =
                motion.duration(c - p, reverse, true) +
                Motion::travel(float(M_PI_2), motion.omega, motion.alpha, motion.alpha) +
                Motion::travel(shift, reverse, motion.brake, motion.accel);
            if (duration + dt > (along + back - a.clearance) / approaching) continue;
          } else if ((back + a.clearance + buffer) / reverse + horizon >
                     (along + back) / approaching)
            continue;
          lateral_hold = false;
          axis = forward;
          corner = c;
          bay = target;
          started = now;
          id = a.id;
          returning = false;
          active = true;
          return true;
        }
      }
    }
    return false;
  }
  template <class Free>
  void score(const float *x, const float *y, float *cost, size_t n, size_t steps, Point p,
             float scale, float weight, Free free) const {
    const float behind = (p - corner).dot(axis);
    Point target = !lateral_hold && behind > scale * .45f ? corner : bay;
    if (!free(target)) return;
    guide(x, y, cost, n, steps, target, scale, weight);
  }
  static void guide(const float *x, const float *y, float *cost, size_t n, size_t steps,
                    Point target, float scale, float weight) {
    for (size_t i = 0; i < n; ++i, x += steps, y += steps) {
      float sum = 0;
      for (size_t j = 1; j <= 4; ++j) {
        size_t k = (j * steps - 1) / 4;
        Point d = Point{x[k], y[k]} - target;
        sum += d.length();
      }
      cost[i] += weight * sum / (4 * scale);
    }
  }
};
}  // namespace predictive
