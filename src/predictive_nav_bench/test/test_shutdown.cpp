#include "lifecycle.hpp"
#include <gtest/gtest.h>
#include <vector>

TEST(Shutdown, NavigationBeforeLocalizationEvenOnFailure) {
  using Manage = nav2_msgs::srv::ManageLifecycleNodes;
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("test_teardown", "/bench_shutdown_test");
  bench::LifecycleManagers managers(*node);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::vector<std::string> calls;
  bool accept = true;
  auto manager = [&](std::string name) {
    return node->create_service<Manage>(
        "lifecycle_manager_" + name + "/manage_nodes",
        [&, name](Manage::Request::SharedPtr req, Manage::Response::SharedPtr res) {
          EXPECT_EQ(req->command, Manage::Request::SHUTDOWN);
          calls.push_back(name);
          res->success = accept || name == "localization";
        });
  };
  auto nav = manager("navigation");
  auto loc = manager("localization");
  EXPECT_TRUE(managers.shutdown(executor));
  accept = false;
  EXPECT_FALSE(managers.shutdown(executor));
  EXPECT_EQ(calls,
            (std::vector<std::string>{"navigation", "localization", "navigation", "localization"}));
  rclcpp::shutdown();
}

TEST(Startup, MissingLocalizationReplyStopsBeforeNavigation) {
  using namespace std::chrono_literals;
  using Manage = nav2_msgs::srv::ManageLifecycleNodes;
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("test_startup", "/bench_startup_test");
  bench::LifecycleManagers managers(*node);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  int requests = 0;
  auto loc = node->create_service<Manage>(
      "lifecycle_manager_localization/manage_nodes",
      [&](std::shared_ptr<rmw_request_id_t>, Manage::Request::SharedPtr req) {
        EXPECT_EQ(req->command, Manage::Request::STARTUP);
        ++requests;  // Deliberately leave this deferred response unanswered.
      });
  auto nav = node->create_service<Manage>(
      "lifecycle_manager_navigation/manage_nodes",
      [](Manage::Request::SharedPtr, Manage::Response::SharedPtr) { ADD_FAILURE(); });
  auto error = managers.startup(executor, std::chrono::steady_clock::now() + 500ms);
  executor.spin_some();
  EXPECT_EQ(requests, 1);
  EXPECT_EQ(error, "/bench_startup_test/lifecycle_manager_localization/manage_nodes startup timed out");
  rclcpp::shutdown();
}
