#include "simulation.hpp"
#include <gz/msgs/pose_v.pb.h>
#include <gz/msgs/twist.pb.h>
#include <gz/transport/Node.hh>
#include <mutex>

namespace bench {
struct Simulation::Impl {
  std::mutex mutex;
  std::vector<Frame> queue;
  std::vector<gz::transport::Node::Publisher> control;
  gz::transport::Node transport;

  void receive(const gz::msgs::Pose_V &msg) {
    Frame frame{};
    auto &ts = msg.header().stamp();
    frame.stamp = ts.sec() + 1e-9 * ts.nsec();
    frame.movers.resize(control.size());
    size_t found = 0;
    for (const auto &pose : msg.pose()) {
      Point p{pose.position().x(), pose.position().y()};
      if (pose.name() == "turtlebot3_waffle") {
        frame.robot = p;
        auto &q = pose.orientation();
        frame.yaw = std::atan2(2 * (q.w() * q.z() + q.x() * q.y()),
                               1 - 2 * (q.y() * q.y() + q.z() * q.z()));
        ++found;
      }
      for (size_t i = 0; i < control.size(); ++i) {
        if (pose.name() == "mover_" + std::to_string(i)) {
          frame.movers[i] = p;
          ++found;
        }
      }
    }
    if (found != control.size() + 1) return;
    std::lock_guard<std::mutex> lock(mutex);
    queue.push_back(std::move(frame));
  }
};

Simulation::Simulation(size_t count) : impl_(std::make_unique<Impl>()) {
  for (size_t i = 0; i < count; ++i)
    impl_->control.push_back(impl_->transport.Advertise<gz::msgs::Twist>(
        "/model/mover_" + std::to_string(i) + "/cmd_vel"));
  if (!impl_->transport.Subscribe("/world/default/dynamic_pose/info", &Impl::receive, impl_.get()))
    throw std::runtime_error("Cannot subscribe to Gazebo world poses");
}
Simulation::~Simulation() = default;

std::vector<Frame> Simulation::drain() {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  std::vector<Frame> result;
  result.swap(impl_->queue);
  return result;
}

void Simulation::drive(size_t i, Point cmd) {
  gz::msgs::Twist twist;
  twist.mutable_linear()->set_x(cmd.x);
  twist.mutable_linear()->set_y(cmd.y);
  impl_->control.at(i).Publish(twist);
}
}  // namespace bench
