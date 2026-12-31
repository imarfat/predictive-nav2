#include "simulation.hpp"
#include "lifecycle.hpp"
#include <filesystem>
#include <fstream>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav2_msgs/msg/collision_monitor_state.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

namespace bench {
using namespace std::chrono_literals;
using Action = nav2_msgs::action::NavigateToPose;
using Client = rclcpp_action::Client<Action>;
using Clock = std::chrono::steady_clock;
using Trigger = std_srvs::srv::Trigger;
using Scan = sensor_msgs::msg::LaserScan;
using Imu = sensor_msgs::msg::Imu;
using Odom = nav_msgs::msg::Odometry;
using Grid = nav_msgs::msg::OccupancyGrid;
using Path = nav_msgs::msg::Path;
using Sample = std_msgs::msg::Float64;

class Trial : public rclcpp::Node {
  const std::filesystem::path dir_ = declare_parameter<std::string>("directory", "");
  const Json spec_ = Json::parse(std::ifstream(dir_ / "trial.json"));
  Simulation sim_{spec_.at("movers").size()};
  LifecycleManagers managers_{*this};
  tf2_ros::Buffer tf_{get_clock()};
  tf2_ros::TransformListener listener_{tf_, this, false};
  Client::SharedPtr client_ = rclcpp_action::create_client<Action>(this, "navigate_to_pose");
  rclcpp::Client<Trigger>::SharedPtr active_ =
      create_client<Trigger>("lifecycle_manager_navigation/is_active");
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  Metrics metrics_;
  bool map_ = false, running_ = false, nav_ready_ = false, pending_ = false;
  double scan_ = 0, imu_ = 0, wheel_ = 0, odom_ = 0, start_ = 0, elapsed_ = 0;
  double wheel_peak_ = 0, odom_peak_ = 0;
  int plans_ = 0;
  std::string action_, detail_;
  std::optional<Frame> latest_;
  Scan initial_scan_;
  Json diagnostics_ = Json::object();

  // At rest, project measured endpoints from the configured laser mount.
  // Compare them with surfaces in the evaluation scene, never with Nav2 output.
  void check_spawn() {
    const auto &f = *latest_;
    const auto &s = initial_scan_;
    std::vector<double> errors;
    for (size_t i = 0; i < s.ranges.size(); ++i) {
      double r = s.ranges[i];
      if (!(r > s.range_min && r < s.range_max)) continue;
      const double a = f.yaw + s.angle_min + i * s.angle_increment;
      Point hit{f.robot.x - 0.064 * std::cos(f.yaw) + r * std::cos(a),
                f.robot.y - 0.064 * std::sin(f.yaw) + r * std::sin(a)};
      double error = std::numeric_limits<double>::infinity();
      for (const auto &wall : spec_["walls"])
        error = std::min(error, std::abs(wallGap(hit, wall) + radius));
      for (size_t k = 0; k < f.movers.size(); ++k)
        error = std::min(error, std::abs(distance(hit, f.movers[k]) -
                                         spec_["movers"][k]["radius"].get<double>()));
      errors.push_back(error);
    }
    std::sort(errors.begin(), errors.end());
    diagnostics_["scan_median_surface_error_m"] = errors.at(errors.size() / 2);
    diagnostics_["spawn_xy_m"] = {f.robot.x, f.robot.y};
    diagnostics_["spawn_yaw_rad"] = f.yaw;
  }

  void check_pose(const std::string &phase) {
    if (!latest_) return;
    try {
      const auto pose = tf_.lookupTransform("map", "base_footprint", tf2::TimePointZero);
      auto &p = pose.transform.translation;
      diagnostics_[phase + "_localization_error_m"] = distance({p.x, p.y}, latest_->robot);
    } catch (const tf2::TransformException &) {
      diagnostics_[phase + "_localization_error_m"] = nullptr;
    }
  }
  std::ofstream trace_{dir_ / "poses.jsonl"};
  std::ofstream safety_{dir_ / "safety.jsonl"};
  rclcpp_action::ClientGoalHandle<Action>::SharedPtr handle_;

  void subscribe() {
    auto sensor = rclcpp::SensorDataQoS();
    using Twist = geometry_msgs::msg::Twist;
    using State = nav2_msgs::msg::CollisionMonitorState;
    // Unstamped commands and state transitions use evaluator receipt time.
    // This is a passive tap, never a publisher or a drive acknowledgement.
    for (std::string topic : {"cmd_vel_nav", "cmd_vel_smoothed", "cmd_vel"})
      subs_.push_back(create_subscription<Twist>(topic, 50, [this, topic](const Twist &v) {
        if (running_)
          safety_ << Json{now().seconds() - start_, topic, v.linear.x, v.angular.z}.dump() << '\n';
      }));
    subs_.push_back(create_subscription<State>("collision_monitor_state", 50, [this](const State &s) {
      if (running_)
        safety_ << Json{now().seconds() - start_, "state", s.action_type, s.polygon_name}.dump()
                << '\n';
    }));
    subs_.push_back(create_subscription<Scan>("scan", sensor, [this](const Scan &s) {
      if (s.header.frame_id == "base_scan" && s.ranges.size() >= 300 &&
          std::count_if(s.ranges.begin(), s.ranges.end(), [&](float v) {
            return std::isfinite(v) && v > s.range_min && v < s.range_max;
          }) > 100) {
        scan_ = rclcpp::Time(s.header.stamp).seconds();
        if (!running_) initial_scan_ = s;
        else
          safety_ << Json{now().seconds() - start_, "scan", scan_ - start_, s.angle_min,
                          s.angle_increment, s.range_min, s.range_max, s.ranges}.dump() << '\n';
      }
    }));
    subs_.push_back(create_subscription<Imu>("imu", sensor, [this](const Imu &s) {
      if (s.header.frame_id == "imu_link" && std::isfinite(s.angular_velocity.z)) {
        imu_ = rclcpp::Time(s.header.stamp).seconds();
        if (!running_) {
          diagnostics_["initial_gyro_z_radps"] = s.angular_velocity.z;
          diagnostics_["initial_accel_z_mps2"] = s.linear_acceleration.z;
        }
      }
    }));
    for (bool raw : {true, false})
      subs_.push_back(create_subscription<Odom>(
          raw ? "wheel/odom" : "odom", sensor, [this, raw](const Odom &s) {
            const double speed = std::abs(s.twist.twist.linear.x);
            if (s.header.frame_id == "odom" && s.child_frame_id == "base_footprint" &&
                std::isfinite(speed)) {
              (raw ? wheel_ : odom_) = rclcpp::Time(s.header.stamp).seconds();
              if (running_)
                safety_ << Json{now().seconds() - start_, raw ? "wheel" : "odom",
                                (raw ? wheel_ : odom_) - start_, s.twist.twist.linear.x,
                                s.twist.twist.angular.z}.dump() << '\n';
              auto &peak = raw ? wheel_peak_ : odom_peak_;
              peak = std::max(peak, speed);
            }
          }));
    subs_.push_back(create_subscription<Grid>(
        "map", rclcpp::QoS(1).transient_local(),
        [this](const Grid &g) { map_ = g.header.frame_id == "map" && !g.data.empty(); }));
    subs_.push_back(create_subscription<Path>("plan", 10, [this](const Path &p) {
      if (running_ && p.header.frame_id == "map" && !p.poses.empty()) ++plans_;
    }));
    subs_.push_back(
        create_subscription<Sample>("benchmark/controller_ms", 100, [this](const Sample &s) {
          if (running_) metrics_.calls.push_back(s.data);
        }));
  }

  bool ready(double now_s) {
    if (!nav_ready_ && !pending_ && active_->service_is_ready()) {
      pending_ = true;
      active_->async_send_request(std::make_shared<Trigger::Request>(),
                                  [this](rclcpp::Client<Trigger>::SharedFuture result) {
                                    nav_ready_ = result.get()->success;
                                    pending_ = false;
                                  });
    }
    const double oldest = std::min({imu_, scan_, wheel_, odom_});
    return oldest > 0 && now_s - oldest < 0.7 && latest_ &&
           std::abs(now_s - latest_->stamp) < 0.3 && map_ && nav_ready_ &&
           managers_.ready() && client_->action_server_is_ready() &&
           tf_.canTransform("map", "base_scan", tf2::TimePointZero) &&
           tf_.canTransform("odom", "imu_link", tf2::TimePointZero) &&
           tf_.canTransform("map", "base_footprint", tf2::TimePointZero);
  }

  void send() {
    Action::Goal goal;
    auto &g = spec_.at("goal");
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = now();
    auto &p = goal.pose.pose;
    p.position.x = g[0];
    p.position.y = g[1];
    p.orientation.z = std::sin(g[2].get<double>() / 2);
    p.orientation.w = std::cos(g[2].get<double>() / 2);
    Client::SendGoalOptions options;
    options.goal_response_callback = [this](auto h) {
      handle_ = h;
      if (!h) action_ = "rejected";
    };
    options.feedback_callback = [this](auto, auto feedback) {
      while (static_cast<int>(metrics_.recovery_times.size()) < feedback->number_of_recoveries)
        metrics_.recovery_times.push_back(now().seconds() - start_);
    };
    options.result_callback = [this](const auto &result) {
      using Code = rclcpp_action::ResultCode;
      action_ = result.code == Code::SUCCEEDED  ? "succeeded"
                : result.code == Code::CANCELED ? "canceled"
                                                : "aborted";
      if (result.result)
        detail_ = std::to_string(result.result->error_code) + " " + result.result->error_msg;
    };
    start_ = now().seconds();
    running_ = true;
    metrics_.observe(*latest_, spec_);
    record(*latest_);
    client_->async_send_goal(goal, options);
    RCLCPP_INFO(get_logger(), "Dispatched NavigateToPose at %.3f s", start_);
  }

  void record(const Frame &f) {
    Json row = {f.stamp - start_, f.robot.x, f.robot.y, f.yaw};
    for (auto &m : f.movers) {
      row.push_back(m.x);
      row.push_back(m.y);
    }
    trace_ << row.dump() << '\n';
  }

  void collect() {
    for (const auto &f : sim_.drain()) {
      latest_ = f;
      if (!running_ || f.stamp < start_) continue;
      metrics_.observe(f, spec_);
      record(f);
    }
  }

 public:
  Trial() : Node("trial") { subscribe(); }
  int run() {
    auto wall_start = Clock::now(), dispatched = wall_start, check = wall_start;
    bool started = false;
    std::string status;
    const double limit = spec_.at("timeout");
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(get_node_base_interface());
    while (rclcpp::ok()) {
      executor.spin_some(20ms);
      collect();
      auto wall = Clock::now();
      double t = now().seconds();
      if (!running_) {
        if (wall - wall_start > 120s) {
          status = "invalid";
          detail_ = started ? "Readiness timeout after Nav2 startup: check TF, map, action and sensors"
                            : "Preflight timeout: check clock, scan, IMU, odometry and lifecycle services";
          break;
        }
        if (wall >= check) {
          check = wall + 250ms;
          if (!started) {
            // Let DDS endpoints match while Gazebo and the sensor pipeline initialize.
            // No map, AMCL transform or navigation action exists before STARTUP.
            if (t > 0 && std::min({imu_, scan_, wheel_, odom_}) > 0 && managers_.ready()) {
              detail_ = managers_.startup(executor, wall_start + 120s);
              if (!detail_.empty()) {
                status = "invalid";
                break;
              }
              started = true;
            }
          } else if (ready(t)) {
            if (distance(latest_->robot, {spec_["start"][0], spec_["start"][1]}) > 0.05) {
              status = "invalid";
              detail_ = "Unexpected spawn position";
              break;
            }
            check_spawn();
            check_pose("initial");
            dispatched = wall;
            send();
          }
        }
      } else {
        elapsed_ = std::max(0., t - start_);
        for (size_t i = 0; i < spec_["movers"].size(); ++i)
          sim_.drive(i, velocity(spec_["movers"][i], elapsed_));
        status = outcome(metrics_, spec_, elapsed_, action_);
        if (t - latest_->stamp > 0.5 || metrics_.max_interval > 0.5 ||
            wall - dispatched > std::chrono::duration<double>(4 * limit + 30)) {
          status = "invalid";
          detail_ = "Truth gap or wall watchdog";
        }
        if (!status.empty()) break;
      }
      std::this_thread::sleep_for(10ms);
    }
    if (!rclcpp::ok()) return 2;
    running_ = false;
    for (size_t i = 0; i < spec_["movers"].size(); ++i) {
      sim_.drive(i, {0, 0});
      const auto &m = spec_["movers"][i];
      if (elapsed_ > m["delay"].get<double>() + 1. && metrics_.displacement.at(i) < 0.1) {
        status = "invalid";
        detail_ = "Mover did not move";
      }
    }
    if (status == "success" &&
        (plans_ == 0 || metrics_.calls.empty() || wheel_peak_ < 0.01 || odom_peak_ < 0.01)) {
      status = "invalid";
      detail_ = "Missing plan, timing or odometry evidence";
    }
    check_pose("final");
    auto report = metrics_.report(status, elapsed_);
    report["diagnostics"] = diagnostics_;
    report.update(Json{{"scenario", spec_["scenario"]},
                       {"seed", spec_["seed"]},
                       {"start_sim_s", start_},
                       {"wall_s", std::chrono::duration<double>(Clock::now() - dispatched).count()},
                       {"action", action_},
                       {"detail", detail_},
                       {"plans", plans_},
                       {"wheel_peak_mps", wheel_peak_},
                       {"odom_peak_mps", odom_peak_},
                       {"map_received", map_},
                       {"navigation_active", nav_ready_},
                       {"last_scan_s", scan_},
                       {"last_imu_s", imu_},
                       {"controller_ms", metrics_.calls}});
    trace_.close();
    safety_.close();
    std::ofstream out(dir_ / "result.tmp");
    out << report.dump(2) << '\n';
    out.close();
    // Preserve the measurement even if teardown fails. A recording failure must
    // also pass through cancellation and lifecycle shutdown.
    std::error_code error;
    if (out && trace_ && safety_)
      std::filesystem::rename(dir_ / "result.tmp", dir_ / "result.json", error);
    bool clean = out && trace_ && safety_ && !error;
    if (!clean) {
      RCLCPP_ERROR(get_logger(), "Cannot finalize benchmark files in %s", dir_.c_str());
    } else {
      RCLCPP_INFO(get_logger(), "Trial %s: %s", status.c_str(), detail_.c_str());
    }
    if (handle_ && action_.empty()) {
      try {
        client_->async_cancel_goal(handle_);
        const auto deadline = Clock::now() + 5s;
        while (action_.empty() && rclcpp::ok() && Clock::now() < deadline)
          executor.spin_once(50ms);
        if (action_.empty()) {
          RCLCPP_ERROR(get_logger(), "Goal did not terminate after cancellation");
          clean = false;
        }
      } catch (const std::exception &error) {
        RCLCPP_ERROR(get_logger(), "Goal cancellation failed: %s", error.what());
        clean = false;
      }
    }
    if (!managers_.shutdown(executor) || !clean) return 3;
    return status == "invalid" ? 2 : 0;
  }
};
}  // namespace bench

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  int result = std::make_shared<bench::Trial>()->run();
  rclcpp::shutdown();
  return result;
}
