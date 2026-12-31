#pragma once
#include <rclcpp/rclcpp.hpp>
namespace tracking {
rclcpp::Node::SharedPtr make_node(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
}
