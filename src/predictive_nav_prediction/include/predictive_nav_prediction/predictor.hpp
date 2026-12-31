#pragma once
#include <Eigen/Core>
#include <cstdint>
#include <deque>
#include <map>
#include <vector>

namespace prediction {
using Vec = Eigen::Vector2d;
using Time = int64_t;  // nanoseconds, one clock domain
struct Config {
  Time step = 50000000;
  int steps = 56;
  Time max_age = 700000000;
  double spectral_density = .20;  // prior m^2/s^3 per axis
  bool adaptive_noise = true;
};
struct State {
  uint64_t id;
  Vec position, velocity;
  Eigen::Matrix4d covariance;
  double radius;
  Time observed;
  bool coasting;
};
struct Sample {
  Time stamp;
  Vec center;
  Eigen::Matrix2d covariance;
};
struct Forecast {
  uint64_t id;
  double radius;
  Time observed;
  bool coasting;
  std::vector<Sample> samples;
};

class Predictor {
 public:
  explicit Predictor(Config config = {});
  // Each input replaces the complete snapshot. Invalid states are discarded.
  bool update(Time stamp, const std::vector<State>& states);
  std::vector<Forecast> forecast(Time origin) const;
  void reset();

 private:
  struct History {
    State state;
    std::deque<std::pair<Time, Vec>> measured;
    double turn = 0, acceleration = 0;
    void estimate();
    double density(Time origin, const Config& cfg) const;
    Vec displacement(double seconds) const;
  };
  Config cfg_;
  Time source_ = -1;
  std::map<uint64_t, History> tracks_;
};
}  // namespace prediction
