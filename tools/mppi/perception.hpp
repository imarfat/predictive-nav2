#pragma once
#include <predictive_nav_msgs/msg/obstacle_prediction_array.hpp>
#include <predictive_nav_msgs/msg/tracked_obstacle_array.hpp>
#include <predictive_nav_prediction/predictor.hpp>
#include <predictive_nav_tracking/tracker.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

// Same sensor pipeline for every arm. No access to scene objects or mover identities.
struct Perception {
  using Tracks = predictive_nav_msgs::msg::TrackedObstacleArray;
  using Forecast = predictive_nav_msgs::msg::ObstaclePredictionArray;
  using Stats = std_msgs::msg::Float64MultiArray;
  tracking::Tracker tracker;
  prediction::Predictor predictor;
  rclcpp_lifecycle::LifecyclePublisher<Tracks>::SharedPtr tracks;
  rclcpp_lifecycle::LifecyclePublisher<Forecast>::SharedPtr forecasts;
  rclcpp::Subscription<Stats>::SharedPtr stats;
  rclcpp::Clock::SharedPtr clock;
  int64_t now = 0, source = 0;
  std::vector<double> timing;
  std::vector<int> counts;
  int max_tracks = 0;
  Forecast msg;
  explicit Perception(rclcpp_lifecycle::LifecycleNode &node) : clock(node.get_clock()) {
    tracks = node.create_publisher<Tracks>("tracked_obstacles", 1);
    forecasts = node.create_publisher<Forecast>("predicted_obstacles", 1);
    tracks->on_activate();
    forecasts->on_activate();
    stats = node.create_subscription<Stats>("predictive_risk/stats", 100, [this](const Stats &s) {
      timing.push_back(s.data.at(0));
      counts.push_back(s.data.at(1));
    });
    if (rcl_enable_ros_time_override(clock->get_clock_handle()) != RCL_RET_OK)
      throw std::runtime_error("Clock override failed");
  }
  void tick(int k) {
    now = 1000000000LL + 50000000LL * k;
    if (rcl_set_ros_time_override(clock->get_clock_handle(), now) != RCL_RET_OK)
      throw std::runtime_error("Controller clock failed");
  }
  void scan(const sensor_msgs::msg::LaserScan &s, tracking::Pose laser) {
    auto ds = tracking::detect({s.angle_min, s.angle_increment, s.range_min, s.range_max, s.ranges},
                               laser, laser, {});
    source = now;
    Tracks out;
    out.header.frame_id = "map";
    out.header.stamp = rclcpp::Time(now);
    std::vector<prediction::State> states;
    for (const auto &tr : tracker.update(now * 1e-9, ds)) {
      auto &o = out.obstacles.emplace_back();
      o.id = tr.id;
      o.radius = tr.radius;
      o.center.x = tr.state.x();
      o.center.y = tr.state.y();
      o.velocity.x = tr.state[2];
      o.velocity.y = tr.state[3];
      for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) o.covariance[4 * i + j] = tr.covariance(i, j);
      auto seen = int64_t(std::llround(tr.last_seen * 1e9));
      o.coasting = seen < now;
      o.last_observation = rclcpp::Time(seen);
      states.push_back({tr.id, tr.state.head<2>(), tr.state.tail<2>(), tr.covariance, tr.radius,
                        seen, o.coasting});
    }
    tracks->publish(out);
    predictor.update(source, states);
    max_tracks = std::max(max_tracks, int(states.size()));
  }
  void publish() {
    msg.header.frame_id = "map";
    msg.header.stamp = rclcpp::Time(now);
    msg.source_stamp = rclcpp::Time(source);
    msg.step = rclcpp::Duration::from_seconds(.05);
    msg.obstacles.clear();
    for (auto &f : predictor.forecast(now)) {
      auto &o = msg.obstacles.emplace_back();
      o.id = f.id;
      o.coasting = f.coasting;
      o.radius = f.radius;
      o.last_observation = rclcpp::Time(f.observed);
      for (auto &v : f.samples) {
        auto &p = o.samples.emplace_back();
        p.stamp = rclcpp::Time(v.stamp);
        p.center.x = v.center.x();
        p.center.y = v.center.y();
        p.covariance = {v.covariance(0, 0), v.covariance(0, 1), v.covariance(1, 0),
                        v.covariance(1, 1)};
      }
    }
    forecasts->publish(msg);
  }
};
