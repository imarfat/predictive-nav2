#pragma once
#include <rclcpp/rclcpp.hpp>
namespace prediction {
rclcpp::Node::SharedPtr make_node(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
}
