#include "lifecycle.hpp"
#include <gtest/gtest.h>
#include <vector>
#include <nav2_lifecycle_manager/lifecycle_manager.hpp>
#include <nav2_util/lifecycle_node.hpp>

class BondedNode : public nav2_util::LifecycleNode {
 public:
  using nav2_util::LifecycleNode::LifecycleNode;
  nav2_util::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override {
    createBond();
    return nav2_util::CallbackReturn::SUCCESS;
  }
  nav2_util::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override {
    destroyBond();
    return nav2_util::CallbackReturn::SUCCESS;
  }
};

TEST(Shutdown, RealManagersFinalizeNodes) {
  using namespace std::chrono_literals;
  using State = lifecycle_msgs::msg::State;
  using Node = BondedNode;
  rclcpp::init(0, nullptr);
  const std::string ns = "/bench_manager_test";
  auto trial = std::make_shared<rclcpp::Node>("trial", ns);
  bench::LifecycleManagers managers(*trial);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(trial);
  auto controller = std::make_shared<Node>("controller", ns);
  auto localizer = std::make_shared<Node>("localizer", ns);
  executor.add_node(controller->get_node_base_interface());
  executor.add_node(localizer->get_node_base_interface());
  auto manager = [&](std::string role, std::string target) {
    rclcpp::NodeOptions options;
    options.arguments(
        {"--ros-args", "-r", "__ns:=" + ns, "-r", "__node:=lifecycle_manager_" + role});
    options.append_parameter_override("node_names", std::vector<std::string>{target});
    options.append_parameter_override("autostart", false);

    auto m = std::make_shared<nav2_lifecycle_manager::LifecycleManager>(options);
    executor.add_node(m);
    return m;
  };
  auto nav = manager("navigation", "controller");
  auto loc = manager("localization", "localizer");
  auto active = [&] {
    return managers.ready() &&
           controller->get_current_state().id() == State::PRIMARY_STATE_ACTIVE &&
           localizer->get_current_state().id() == State::PRIMARY_STATE_ACTIVE;
  };
  auto deadline = std::chrono::steady_clock::now() + 6s;
  while (!managers.ready() && std::chrono::steady_clock::now() < deadline) executor.spin_once(20ms);
  executor.spin_some();
  EXPECT_TRUE(managers.ready());
  EXPECT_FALSE(active());
  EXPECT_EQ(managers.startup(executor, deadline), "");
  while (!active() && std::chrono::steady_clock::now() < deadline) executor.spin_once(20ms);
  EXPECT_TRUE(active());
  if (active()) {
    EXPECT_TRUE(managers.shutdown(executor));
    EXPECT_EQ(controller->get_current_state().id(), State::PRIMARY_STATE_FINALIZED);
    EXPECT_EQ(localizer->get_current_state().id(), State::PRIMARY_STATE_FINALIZED);
  }
  rclcpp::shutdown();
}
