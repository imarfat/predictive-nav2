#pragma once
#include <nav2_collision_monitor/collision_monitor_node.hpp>
#include <nav2_velocity_smoother/velocity_smoother.hpp>
#include <nav2_costmap_2d/footprint.hpp>

// Step the installed OPEN_LOOP smoother explicitly once per 50 ms model tick.
struct Smoother : nav2_velocity_smoother::VelocitySmoother {
  using VelocitySmoother::VelocitySmoother;
  void tick(const geometry_msgs::msg::Twist &input) {
    inputCommandCallback(std::make_shared<geometry_msgs::msg::Twist>(input));
    smootherTimer();
  }
};

struct Monitor : nav2_collision_monitor::CollisionMonitor {
  using CollisionMonitor::CollisionMonitor;
  void frame(std::string base, std::string child, double x, double y, double yaw) {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.frame_id = base;
    tf.child_frame_id = child;
    tf.transform.translation.x = x;
    tf.transform.translation.y = y;
    tf.transform.rotation.z = std::sin(yaw / 2);
    tf.transform.rotation.w = std::cos(yaw / 2);
    tf_buffer_->setTransform(tf, "fixture", true);
  }
};

class Chain {
  using Scan = sensor_msgs::msg::LaserScan;
  using Foot = geometry_msgs::msg::PolygonStamped;
  using State = nav2_msgs::msg::CollisionMonitorState;
  using Twist = geometry_msgs::msg::Twist;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::shared_ptr<Monitor> monitor_;
  std::shared_ptr<Smoother> smoother_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<Scan>::SharedPtr scans_;
  rclcpp::Publisher<Foot>::SharedPtr feet_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  bool received_ = false;

 public:
  Twist smoothed, output;
  State state;
  explicit Chain(const std::vector<geometry_msgs::msg::Point> &footprint) {
    rclcpp::NodeOptions options;
    options.use_intra_process_comms(true);
    options.arguments({"--ros-args", "-r", "cmd_vel:=fixture_output",
                       "-r", "cmd_vel_smoothed:=fixture_input", "-r", "scan:=fixture_scan",
                       "-r", "/local_costmap/published_footprint:=/fixture_footprint",
                       "-r", "collision_monitor_state:=fixture_state"});
    node_ = std::make_shared<rclcpp::Node>("probe", options);
    monitor_ = std::make_shared<Monitor>(options);
    // Keep the smoother off the executor. Its timer must only run on tick().
    smoother_ = std::make_shared<Smoother>(options);
    monitor_->configure();
    smoother_->configure();
    monitor_->activate();
    smoother_->activate();
    monitor_->frame("odom", "base_footprint", 0, 0, 0);
    monitor_->frame("base_footprint", "base_scan", -0.064, 0, 0);
    executor_.add_node(node_);
    executor_.add_node(monitor_->get_node_base_interface());
    scans_ = node_->create_publisher<Scan>("fixture_scan", rclcpp::SensorDataQoS());
    feet_ = node_->create_publisher<Foot>("fixture_footprint", 10);
    subs_.push_back(node_->create_subscription<Twist>("fixture_input", 10,
        [this](const Twist &v) { smoothed = v; }));
    subs_.push_back(node_->create_subscription<Twist>("fixture_output", 10,
        [this](const Twist &v) { output = v; received_ = true; }));
    subs_.push_back(node_->create_subscription<State>("fixture_state", 10,
        [this](const State &s) { state = s; }));
    Foot f;
    f.header.frame_id = "base_footprint";
    f.header.stamp = node_->now();
    f.polygon = nav2_costmap_2d::toPolygon(footprint);
    feet_->publish(f);
    executor_.spin_all(std::chrono::milliseconds(20));
  }

  void scan(Scan s, double age = 0) {
    s.header.frame_id = "base_scan";
    s.header.stamp = node_->now() - rclcpp::Duration::from_seconds(age);
    scans_->publish(s);
    executor_.spin_all(std::chrono::milliseconds(20));
  }

  Twist tick(const Twist &input, double x = -0.064, double y = 0, double yaw = 0) {
    // Express the last scan origin in the current base, including motion since acquisition.
    monitor_->frame("base_footprint", "base_scan", x, y, yaw);
    received_ = false;
    smoother_->tick(input);
    executor_.spin_all(std::chrono::milliseconds(20));
    if (!received_ && (state.action_type != State::STOP || output.linear.x || output.angular.z))
      throw std::runtime_error("Missing Collision Monitor output");
    return output;
  }

  ~Chain() {
    smoother_->deactivate();
    monitor_->deactivate();
    smoother_->cleanup();
    monitor_->cleanup();
  }
};
