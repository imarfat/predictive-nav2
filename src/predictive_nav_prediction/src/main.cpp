#include "node.hpp"
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(prediction::make_node());
  rclcpp::shutdown();
  return 0;
}
