#include "../src/node.hpp"
#include <gtest/gtest.h>
#include <predictive_nav_msgs/msg/obstacle_prediction_array.hpp>
#include <predictive_nav_msgs/msg/tracked_obstacle_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <algorithm>
#include <ctime>
#include <set>

TEST(PredictionNode, FiveHzInputTwentyHzOutputAndExpiry) {
  using namespace std::chrono_literals;
  using Input = predictive_nav_msgs::msg::TrackedObstacleArray;
  using Output = predictive_nav_msgs::msg::ObstaclePredictionArray;
  using Markers = visualization_msgs::msg::MarkerArray;
  using Clock = std::chrono::steady_clock;
  rclcpp::init(0, nullptr);
  rclcpp::NodeOptions options;
  options.use_intra_process_comms(true);
  auto node = prediction::make_node(options);
  auto io = std::make_shared<rclcpp::Node>("test_tracks", options);
  auto pub = io->create_publisher<Input>("tracked_obstacles", 1);
  std::set<std::string> layers;
  std::vector<double> latency;
  Output latest;
  auto states = io->create_subscription<Output>("predicted_obstacles", 1, [&](const Output& msg) {
    latency.push_back((io->now() - rclcpp::Time(msg.header.stamp)).nanoseconds() / 1e3);
    latest = msg;
  });
  auto markers = io->create_subscription<Markers>("prediction_markers", 1, [&](const Markers& m) {
    for (auto& item : m.markers) layers.insert(item.ns);
  });
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(io);
  exec.add_node(node);
  auto until = [&](auto end) {
    while (Clock::now() < end)
      exec.spin_once(std::max(Clock::duration::zero(), end - Clock::now()));
  };
  until(Clock::now() + 100ms);
  ASSERT_TRUE(latency.empty());
  auto start = Clock::now();
  auto cpu = std::clock();
  Input msg;
  msg.header.frame_id = "local";
  for (int i = 0; i < 15; ++i) {
    msg.header.stamp = io->now();
    msg.obstacles.resize(3);
    for (size_t j = 0; j < 3; j++) {
      auto& tr = msg.obstacles[j];
      tr.id = 10 + j;
      tr.radius = .22;
      tr.center.x = i * .2;
      tr.center.y = double(j);
      tr.velocity.x = 1.;
      tr.last_observation = msg.header.stamp;
      for (int k = 0; k < 4; k++) tr.covariance[5 * k] = .01;
    }
    pub->publish(msg);
    until(start + (i + 1) * 200ms);
    ASSERT_EQ(latest.obstacles.size(), 3u);
    EXPECT_EQ(latest.header.frame_id, "local");
    EXPECT_EQ(latest.source_stamp, msg.header.stamp);
    EXPECT_EQ(latest.step.nanosec, 50000000u);
    auto& tr = latest.obstacles[1];
    EXPECT_EQ(tr.id, 11u);
    ASSERT_EQ(tr.samples.size(), 56u);
    EXPECT_EQ(rclcpp::Time(tr.samples.back().stamp).nanoseconds(),
              rclcpp::Time(latest.header.stamp).nanoseconds() + 2800000000LL);
    const double t =
        (rclcpp::Time(tr.samples.back().stamp) - rclcpp::Time(msg.header.stamp)).seconds();
    EXPECT_NEAR(tr.samples.back().center.x, i * .2 + t, 1e-7);
    EXPECT_GT(tr.samples.back().covariance[0], .01);
  }
  double pct = 100. * (std::clock() - cpu) / CLOCKS_PER_SEC /
               std::chrono::duration<double>(Clock::now() - start).count();
  ASSERT_GE(latency.size(), 55u);
  EXPECT_LE(latency.size(), 61u);
  std::sort(latency.begin(), latency.end());
  std::cout << "Forecast probe: arrays " << latency.size() << ", CPU percent " << pct
            << ", receipt us p50 " << latency[latency.size() / 2] << ", p95 "
            << latency[latency.size() * 95 / 100] << ", max " << latency.back() << std::endl;
  for (auto ns : {"trajectories", "footprints", "forecast_ids", "prediction_95"})
    EXPECT_TRUE(layers.count(ns));
  until(Clock::now() + 650ms);
  EXPECT_TRUE(latest.obstacles.empty());
  auto n = latency.size();
  until(Clock::now() + 100ms);
  EXPECT_EQ(latency.size(), n);
  rclcpp::shutdown();
}
