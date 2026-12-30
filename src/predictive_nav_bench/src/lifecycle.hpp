#pragma once

#include <algorithm>
#include <chrono>
#include <string>
#include <nav2_msgs/srv/manage_lifecycle_nodes.hpp>
#include <rclcpp/rclcpp.hpp>

namespace bench {

class LifecycleManagers {
  using Manage = nav2_msgs::srv::ManageLifecycleNodes;
  using Client = rclcpp::Client<Manage>;
  rclcpp::Logger logger_;
  Client::SharedPtr navigation_, localization_;

  std::string transition(rclcpp::Executor &executor, const Client::SharedPtr &client,
                         uint8_t command, std::chrono::steady_clock::duration timeout) {
    using namespace std::chrono_literals;
    const std::string label = std::string(client->get_service_name()) +
                              (command == Manage::Request::STARTUP ? " startup" : " shutdown");
    try {
      if (!client->wait_for_service(3s)) return label + " service unavailable";
      auto request = std::make_shared<Manage::Request>();
      request->command = command;
      RCLCPP_INFO(logger_, "Requesting %s", label.c_str());
      auto future = client->async_send_request(request);
      auto result = executor.spin_until_future_complete(future, timeout);
      if (result != rclcpp::FutureReturnCode::SUCCESS) {
        client->remove_pending_request(future);
        return label + (result == rclcpp::FutureReturnCode::TIMEOUT ? " timed out" : " interrupted");
      }
      if (!future.get()->success) return label + " rejected";
      RCLCPP_INFO(logger_, "Completed %s", label.c_str());
      return {};
    } catch (const std::exception &error) {
      return label + " failed: " + error.what();
    }
  }

 public:
  explicit LifecycleManagers(rclcpp::Node &node)
      : logger_(node.get_logger()),
        navigation_(node.create_client<Manage>("lifecycle_manager_navigation/manage_nodes")),
        localization_(node.create_client<Manage>("lifecycle_manager_localization/manage_nodes")) {}

  bool ready() const { return navigation_->service_is_ready() && localization_->service_is_ready(); }

  std::string startup(rclcpp::Executor &executor, std::chrono::steady_clock::time_point deadline) {
    using namespace std::chrono_literals;
    for (const auto &client : {localization_, navigation_}) {
      const auto remaining = deadline - std::chrono::steady_clock::now();
      if (remaining <= 0s) return "Startup deadline exceeded";
      auto error = transition(executor, client, Manage::Request::STARTUP,
                              std::min<std::chrono::steady_clock::duration>(remaining, 30s));
      // A lost response leaves the manager state uncertain. Never repeat STARTUP.
      if (!error.empty()) return error;
    }
    return {};
  }

  bool shutdown(rclcpp::Executor &executor) {
    using namespace std::chrono_literals;
    bool clean = true;
    for (const auto &client : {navigation_, localization_}) {
      auto error = transition(executor, client, Manage::Request::SHUTDOWN, 15s);
      if (!error.empty()) {
        RCLCPP_ERROR(logger_, "%s", error.c_str());
        clean = false;
      }
    }
    return clean;
  }
};
}  // namespace bench
