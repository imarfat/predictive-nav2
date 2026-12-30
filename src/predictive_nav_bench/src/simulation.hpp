#pragma once
#include "metrics.hpp"
#include <memory>

namespace bench {
// Keep Gazebo transport out of the controller and ROS TF graph.
class Simulation {
  struct Impl;
  std::unique_ptr<Impl> impl_;

 public:
  explicit Simulation(size_t count);
  ~Simulation();
  std::vector<Frame> drain();
  void drive(size_t i, Point command);
};
}  // namespace bench
