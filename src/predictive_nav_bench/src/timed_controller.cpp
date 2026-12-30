#include <chrono>
#include <nav2_core/controller.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <pluginlib/class_loader.hpp>
#include <std_msgs/msg/float64.hpp>

namespace bench {
class TimedController final : public nav2_core::Controller {
  using Clock = std::chrono::steady_clock;
  using Sample = std_msgs::msg::Float64;

  nav2_core::Controller::Ptr mppi_;
  rclcpp_lifecycle::LifecyclePublisher<Sample>::SharedPtr times_;

  void report(Clock::time_point start) {
    Sample sample;
    sample.data = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
    times_->publish(sample);
  }

 public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr &parent, std::string name,
                 std::shared_ptr<tf2_ros::Buffer> tf,
                 std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map) override {
    times_ = parent.lock()->create_publisher<Sample>("benchmark/controller_ms", 100);
    // LifecycleNode retains weak references to MPPI publishers after cleanup.
    // Keep their library loaded for the lifetime of the hosting plugin library.
    static pluginlib::ClassLoader<nav2_core::Controller> loader("nav2_core",
                                                                "nav2_core::Controller");
    mppi_ = loader.createSharedInstance("nav2_mppi_controller::MPPIController");
    mppi_->configure(parent, name, tf, map);
  }
  void activate() override {
    mppi_->activate();
    times_->on_activate();
  }
  void deactivate() override {
    times_->on_deactivate();
    mppi_->deactivate();
  }
  void cleanup() override {
    mppi_->cleanup();
    mppi_.reset();
    times_.reset();
  }
  void reset() override { mppi_->reset(); }
  bool cancel() override { return mppi_->cancel(); }
  void setPlan(const nav_msgs::msg::Path &p) override { mppi_->setPlan(p); }
  void setSpeedLimit(const double &speed, const bool &percent) override {
    mppi_->setSpeedLimit(speed, percent);
  }
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
      const geometry_msgs::msg::PoseStamped &pose, const geometry_msgs::msg::Twist &velocity,
      nav2_core::GoalChecker *checker) override {
    const auto start = Clock::now();
    try {
      auto cmd = mppi_->computeVelocityCommands(pose, velocity, checker);
      report(start);
      return cmd;
    } catch (...) {
      report(start);
      throw;
    }
  }
};
}  // namespace bench
PLUGINLIB_EXPORT_CLASS(bench::TimedController, nav2_core::Controller)
