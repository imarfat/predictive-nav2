#include "../src/node.hpp"
#include <gtest/gtest.h>
#include <predictive_nav_msgs/msg/tracked_obstacle_array.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <ctime>
#include <set>

TEST(TrackingNode, TimedTransformPublicationAndMarkers) {
  using namespace std::chrono_literals;
  using Laser = sensor_msgs::msg::LaserScan;
  using Msg = predictive_nav_msgs::msg::TrackedObstacleArray;
  using Viz = visualization_msgs::msg::MarkerArray;
  using TF = tf2_msgs::msg::TFMessage;
  using Clock = std::chrono::steady_clock;
  rclcpp::init(0, nullptr);
  rclcpp::NodeOptions options;
  options.use_intra_process_comms(true);
  auto node = tracking::make_node(options);
  auto io = std::make_shared<rclcpp::Node>("test_laser", options);
  auto laser = io->create_publisher<Laser>("scan", rclcpp::SensorDataQoS());
  auto tf = io->create_publisher<TF>("/tf", 10);
  std::vector<Msg> messages;
  std::set<std::string> layers;
  auto states = io->create_subscription<Msg>("tracked_obstacles", 1,
                                             [&](const Msg &msg) { messages.push_back(msg); });
  auto markers = io->create_subscription<Viz>("tracking_markers", 1, [&](const Viz &array) {
    for (auto &m : array.markers) layers.insert(m.ns);
  });
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(io);
  exec.add_node(node);
  auto until = [&](auto deadline) {
    while (Clock::now() < deadline)
      exec.spin_once(std::max(Clock::duration::zero(), deadline - Clock::now()));
  };
  TF transforms;
  Laser s;
  s.header.frame_id = "laser";
  s.angle_min = -1.8;
  s.angle_increment = .01;
  s.angle_max = 1.79;
  s.range_min = .05;
  s.range_max = 15;
  s.ranges.resize(360);
  auto stamp = [](int k) { return rclcpp::Time(10 + k / 5, (k % 5) * 200000000, RCL_ROS_TIME); };
  // Preload transforms beyond measurement time. Latest TF would be wrong.
  for (int k = 0; k < 26; ++k) {
    auto &tf = transforms.transforms.emplace_back();
    tf.header.frame_id = "odom";
    tf.child_frame_id = "laser";
    tf.header.stamp = stamp(k);
    tf.transform.translation.y = .03 * k;
    tf.transform.rotation.z = tf.transform.rotation.w = std::sqrt(.5);
  }
  s.header.stamp = stamp(0);
  laser->publish(s);
  until(Clock::now() + 150ms);
  ASSERT_TRUE(messages.empty());
  tf->publish(transforms);
  until(Clock::now() + 50ms);
  auto start = Clock::now();
  auto cpu = std::clock();
  std::vector<double> latency;
  uint64_t id = 0;
  for (int k = 0; k < 25; k++) {
    s.header.stamp = stamp(k);
    double d = 2 + .07 * k;
    for (int i = 0; i < 360; i++) {
      double a = s.angle_min + i * s.angle_increment;
      double term = .25 * .25 - d * d * std::sin(a) * std::sin(a);
      s.ranges[i] = term > 0 && k != 10 && k != 11 ? d * std::cos(a) - std::sqrt(term) : INFINITY;
    }
    auto sent = Clock::now();
    laser->publish(s);
    while (messages.size() <= size_t(k) && Clock::now() - sent < 150ms) exec.spin_once(5ms);
    ASSERT_EQ(messages.size(), size_t(k + 1));
    latency.push_back(std::chrono::duration<double, std::micro>(Clock::now() - sent).count());
    auto &msg = messages.back();
    EXPECT_EQ(msg.header.stamp, s.header.stamp);
    EXPECT_EQ(msg.header.frame_id, "odom");
    if (k >= 2) {
      ASSERT_EQ(msg.obstacles.size(), 1u);
      const auto &o = msg.obstacles.front();
      if (k == 2) id = o.id;
      EXPECT_EQ(o.id, id);
      EXPECT_NEAR(o.center.x, 0, .005);
      EXPECT_NEAR(o.center.y, 2 + .10 * k, .02);
      EXPECT_NEAR(o.velocity.y, .50, .05);
      EXPECT_NEAR(o.radius, .25, .005);
      EXPECT_GT(o.covariance[0], 0);
      EXPECT_EQ(o.coasting, k == 10 || k == 11);
      EXPECT_EQ(rclcpp::Time(o.last_observation), stamp(o.coasting ? 9 : k));
    }
    until(start + (k + 1) * 200ms);
  }
  double pct = 100. * (std::clock() - cpu) / CLOCKS_PER_SEC /
               std::chrono::duration<double>(Clock::now() - start).count();
  std::sort(latency.begin(), latency.end());
  std::cout << "5 Hz probe: CPU percent " << pct << ", receipt us p50 " << latency[12] << ", p95 "
            << latency[23] << ", max " << latency.back() << std::endl;
  for (auto ns : {"detections", "ids", "tracks", "velocity", "position_95"})
    EXPECT_TRUE(layers.count(ns));
  laser->publish(s);
  until(Clock::now() + 30ms);
  EXPECT_EQ(messages.size(), 25u);
  // A non-instantaneous scan must wait for TF at its last ray as well.
  s.header.stamp = stamp(25);
  s.time_increment = .00025f;
  laser->publish(s);
  until(Clock::now() + 20ms);
  ASSERT_EQ(messages.size(), 25u);
  auto future = transforms.transforms.back();
  future.header.stamp = stamp(26);
  future.transform.translation.y += .03;
  transforms.transforms = {future};
  tf->publish(transforms);
  until(Clock::now() + 70ms);
  ASSERT_EQ(messages.size(), 26u);
  auto end = stamp(25) + rclcpp::Duration::from_seconds(359 * double(s.time_increment));
  EXPECT_EQ(rclcpp::Time(messages.back().header.stamp), end);
  rclcpp::shutdown();
}
