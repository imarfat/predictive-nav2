// Feed a known planar twist through the real Jazzy filter and TB3 frame tree.
#include <fstream>
#include <iostream>
#include <thread>
#include <robot_localization/ros_filter_types.hpp>
#include <robot_state_publisher/robot_state_publisher.hpp>

using namespace std::chrono_literals;
using Odom = nav_msgs::msg::Odometry;
using Imu = sensor_msgs::msg::Imu;

int check(const char *config, const char *urdf) {
  std::ifstream input(urdf);
  std::string xml{std::istreambuf_iterator<char>(input), {}};
  rclcpp::NodeOptions description;
  description.append_parameter_override("robot_description", xml);
  auto robot = std::make_shared<robot_state_publisher::RobotStatePublisher>(description);
  rclcpp::NodeOptions filter;
  filter.arguments({"ekf_filter_node", "--ros-args", "--params-file", config, "-r",
                    "odometry/filtered:=odom", "-p", "use_sim_time:=false"});
  auto ekf = std::make_shared<robot_localization::RosEkf>(filter);
  ekf->initialize();
  auto source = std::make_shared<rclcpp::Node>("test_measurements");
  tf2_ros::Buffer buffer(source->get_clock());
  tf2_ros::TransformListener listener(buffer, source, false);
  auto wheels = source->create_publisher<Odom>("wheel/odom", 10);
  auto gyro = source->create_publisher<Imu>("imu", 10);
  Odom output;
  auto sub = source->create_subscription<Odom>("odom", 10, [&](const Odom &msg) { output = msg; });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(robot);
  executor.add_node(ekf);
  executor.add_node(source);
  Imu imu;
  imu.header.frame_id = "imu_link";
  imu.angular_velocity.z = 0.25;
  imu.angular_velocity_covariance[8] = 0.0001;
  Odom raw;
  raw.header.frame_id = "odom";
  raw.child_frame_id = "base_footprint";
  raw.twist.twist.linear.x = 0.30;
  raw.twist.covariance[0] = raw.twist.covariance[7] = 0.0001;
  for (int i = 0; i < 60; ++i) {
    imu.header.stamp = raw.header.stamp = source->now();
    wheels->publish(raw);
    gyro->publish(imu);
    executor.spin_some();
    std::this_thread::sleep_for(20ms);
  }
  auto &twist = output.twist.twist;
  std::cout << "FILTER " << output.header.frame_id << " " << output.child_frame_id << " "
            << twist.linear.x << " " << twist.angular.z << " " << output.pose.pose.position.x
            << std::endl;
  const auto laser = buffer.lookupTransform("base_footprint", "base_scan", tf2::TimePointZero);
  const bool valid =
      output.header.frame_id == "odom" && output.child_frame_id == "base_footprint" &&
      std::abs(twist.linear.x - 0.30) < 0.02 && std::abs(twist.angular.z - 0.25) < 0.02 &&
      output.pose.pose.position.x > 0.15 &&
      std::abs(laser.transform.translation.x + 0.064) < 1e-5 &&
      buffer.canTransform("odom", "base_scan", tf2::TimePointZero) &&
      buffer.canTransform("odom", "imu_link", tf2::TimePointZero);
  return valid ? 0 : 1;
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  int result = check(argv[1], argv[2]);
  rclcpp::shutdown();
  return result;
}
