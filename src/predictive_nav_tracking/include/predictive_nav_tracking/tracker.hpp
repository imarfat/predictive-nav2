#pragma once
#include <Eigen/Core>
#include <cstdint>
#include <optional>
#include <vector>

namespace tracking {
using Vec = Eigen::Vector2d;
struct Pose {
  double x = 0, y = 0, yaw = 0;
};
struct Scan {
  double angle, step, min_range, max_range;
  std::vector<float> ranges;
};
struct Detection {
  Vec center;
  double radius, variance;
  bool maintenance_only = false;
};
struct Config {
  double range = 10.0, min_radius = 0.06, max_radius = 0.75;
  double measurement_std = 0.035, acceleration_std = 1.0;
  double min_speed = 0.18, max_speed = 3.0, max_gap = 0.70;
  void validate() const;
};
struct Track {
  uint64_t id;
  Eigen::Vector4d state;
  Eigen::Matrix4d covariance;
  double radius, last_seen;
  Vec anchor;
  double initial_variance;
  int hits = 1;
  bool moving = false;
};

// Sensor poses at first and last ray in a continuous, fixed tracking frame.
std::vector<Detection> detect(const Scan &scan, Pose first, Pose last, const Config &cfg);

class Tracker {
 public:
  explicit Tracker(Config config = {});
  // Seconds in one clock domain. Duplicate or backward stamps are rejected.
  std::vector<Track> update(double stamp, const std::vector<Detection> &detections);
  void reset();

 private:
  Config cfg_;
  std::optional<double> stamp_;
  uint64_t next_id_ = 1;
  std::vector<Track> tracks_;
};
}  // namespace tracking
