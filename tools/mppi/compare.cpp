// Exercise installed Nav2 plugins on the surveyed grid, without Gazebo or live sensors.
#include <fstream>
#include <iostream>
#include <nav2_core/controller.hpp>
#include <nav2_core/global_planner.hpp>
#include <nav2_map_server/map_io.hpp>
#include <nlohmann/json.hpp>
#include <pluginlib/class_loader.hpp>
#include <std_msgs/msg/float64.hpp>

#include <nav2_core/controller_exceptions.hpp>
#include <nav2_core/planner_exceptions.hpp>
#include "monitor.hpp"
#include "scripted.hpp"

using namespace std::chrono_literals;
using Pose = geometry_msgs::msg::PoseStamped;

Pose pose(const nlohmann::json &p) {
  Pose result;
  result.header.frame_id = "map";
  result.pose.position.x = p[0];
  result.pose.position.y = p[1];
  result.pose.orientation.z = std::sin(p[2].get<double>() / 2);
  result.pose.orientation.w = std::cos(p[2].get<double>() / 2);
  return result;
}

#include "perception.hpp"
namespace bench {
using Twist = geometry_msgs::msg::Twist;

// Match the frozen fixture's acceleration-limited displacement exactly.
inline double ramp(double &speed, double target, double acceleration, double dt) {
  const double dv = std::clamp(target - speed, -acceleration * dt, acceleration * dt);
  speed += dv;
  return speed * dt - dv * std::abs(dv) / (2 * acceleration);
}

Json compare(Perception &sensor, const Json &spec, Pose current, const Pose &goal,
             const nav_msgs::msg::OccupancyGrid &grid, nav2_costmap_2d::Costmap2DROS &map,
             nav2_core::GlobalPlanner &planner, nav2_core::Controller &controller,
             nav2_core::GoalChecker &checker, rclcpp::Executor &executor,
             std::vector<double> &samples) {
  Chain chain(map.getRobotFootprint());
  auto &p = current.pose.position;
  double yaw = spec["start"][2], heading = yaw;
  Point laser{};
  Twist speed;
  Metrics metrics;
  auto *cost = map.getCostmap();
  int stops = 0, approaches = 0, plans = 0;
  std::optional<Frame> stop;
  double stop_speed = 0;
  std::string action;
  Json trace = Json::array();
  const int hz = spec.value("scan_hz", 5);
  if (hz != 5 && hz != 10) throw std::invalid_argument("Expected 5 or 10 Hz");
  for (int k = 0;; ++k) {
    sensor.tick(k);
    const double t = k * 0.05;
    auto f = scene(spec, t, {p.x, p.y}, yaw);
    for (size_t i = 0; i < f.movers.size(); ++i)
      if (spec["movers"][i].contains("segments"))
        f.movers[i] = scriptedPosition(spec["movers"][i], t);
    if (spec["scenario"] == "turn" && !spec["movers"][0].contains("segments") && t > 10) {
      auto &m = spec["movers"][0];
      double y = m["y"].get<double>() + (10 - m["delay"].get<double>()) * m["speed"].get<double>();
      f.movers[0] = {-std::min(3., (t - 10) * m["speed"].get<double>()), y};
    }
    metrics.observe(f, spec);
    if (checker.isGoalReached(current.pose, goal.pose, speed)) action = "succeeded";
    auto status = outcome(metrics, spec, t, action);
    if (!status.empty()) {
      if (samples.size() != static_cast<size_t>(k) || samples.empty())
        throw std::runtime_error("Missing controller timing");
      metrics.calls = samples;
      auto row = metrics.report(status, t);
      row.update(Json{{"stop_ticks", stops}, {"approach_ticks", approaches}, {"plans", plans}});
      if (stop && status == "collision") {
        // Diagnostic only. Compare endpoint separation if either body had stayed
        // at its position at the start of the final uninterrupted stop request.
        for (size_t i = 0; i < f.movers.size(); ++i) {
          double envelope = radius + spec["movers"][i]["radius"].get<double>();
          if (distance(f.robot, f.movers[i]) > envelope) continue;
          row["terminal_stop"] = {
              {"mover", i},
              {"lead_s", t - stop->stamp},
              {"speed_at_stop_mps", stop_speed},
              {"terminal_speed_mps", speed.linear.x},
              {"robot_displacement_m", distance(stop->robot, f.robot)},
              {"gap_robot_fixed_m", distance(stop->robot, f.movers[i]) - envelope},
              {"gap_mover_fixed_m", distance(f.robot, stop->movers[i]) - envelope}};
        }
      }
      row["trace"] = std::move(trace);
      row["controller_ms"] = samples;
      row["critic_ms"] = sensor.timing;
      row["aligned_counts"] = sensor.counts;
      row["max_tracks"] = sensor.max_tracks;
      return row;
    }
    if (k % (20 / hz) == 0) {
      heading = yaw;
      laser = {p.x - 0.064 * std::cos(yaw), p.y - 0.064 * std::sin(yaw)};
      auto scan = rays(spec, f, laser);
      sensor.scan(scan, {laser.x, laser.y, yaw});
      chain.scan(scan);
      // A shared 2-D snapshot from the static prior and visible scan endpoints.
      // No mover identity, script or pose is supplied to any plugin.
      for (size_t i = 0; i < grid.data.size(); ++i)
        cost->getCharMap()[i] = grid.data[i] > 0 ? nav2_costmap_2d::LETHAL_OBSTACLE : 0;
      for (size_t i = 0; i < scan.ranges.size(); ++i) {
        double a = yaw + i * scan.angle_increment, r = scan.ranges[i];
        unsigned int x, y;
        if (r <= 2.5 &&
            cost->worldToMap(laser.x + r * std::cos(a), laser.y + r * std::sin(a), x, y))
          cost->setCost(x, y, nav2_costmap_2d::LETHAL_OBSTACLE);
      }
      for (auto &layer : *map.getLayeredCostmap()->getPlugins())
        layer->updateCosts(*cost, 0, 0, grid.info.width, grid.info.height);
    }
    if (k % 20 == 0) {
      try {
        auto path = planner.createPlan(current, goal, [] { return false; });
        if (path.poses.size() >= 2) {
          controller.setPlan(path);
          ++plans;
        }
      } catch (const nav2_core::NoValidPathCouldBeFound &) {
        // Keep the previous path while the obstruction clears.
      }
    }
    sensor.publish();
    executor.spin_some();
    Twist cmd;
    try {
      cmd = controller.computeVelocityCommands(current, speed, &checker).twist;
    } catch (const nav2_core::NoValidControl &) {
      cmd = Twist{};
    }
    executor.spin_some();
    const double dx = laser.x - p.x, dy = laser.y - p.y;
    auto v = chain.tick(cmd, dx * std::cos(yaw) + dy * std::sin(yaw),
                        dy * std::cos(yaw) - dx * std::sin(yaw), heading - yaw);
    if (chain.state.action_type == chain.state.STOP) {
      if (chain.state.polygon_name != "Stop" || v.linear.x || v.angular.z)
        throw std::runtime_error("Unexpected stop state or invalid scan");
      ++stops;
      if (!stop) {
        stop = f;
        stop_speed = speed.linear.x;
      }
    } else {
      stop.reset();
    }
    approaches += chain.state.action_type == chain.state.APPROACH;
    Json frame = {{"t", t},
                  {"x", p.x},
                  {"y", p.y},
                  {"v", speed.linear.x},
                  {"yaw", yaw},
                  {"w", speed.angular.z},
                  {"cmd", cmd.linear.x},
                  {"stop", chain.state.action_type == chain.state.STOP},
                  {"approach", chain.state.action_type == chain.state.APPROACH},
                  {"truth", Json::array()},
                  {"tracks", Json::array()}};
    for (auto &m : f.movers) frame["truth"].push_back({m.x, m.y});
    for (auto &o : sensor.msg.obstacles) {
      auto &a = o.samples.front().center;
      auto &b = o.samples[19].center;
      frame["tracks"].push_back({o.id, a.x, a.y, b.x, b.y, o.coasting});
    }
    trace.push_back(std::move(frame));
    const double ds = ramp(speed.linear.x, v.linear.x, 1., 0.05);
    const double da = ramp(speed.angular.z, v.angular.z, 2., 0.05);
    p.x += ds * std::cos(yaw + da / 2);
    p.y += ds * std::sin(yaw + da / 2);
    yaw += da;
    current.pose.orientation.z = std::sin(yaw / 2);
    current.pose.orientation.w = std::cos(yaw / 2);
  }
}
}  // namespace bench

int check(const std::string &folder) {
  const auto spec = nlohmann::json::parse(std::ifstream(folder + "/trial.json"));
  nav_msgs::msg::OccupancyGrid grid;
  if (nav2_map_server::loadMapFromYaml(folder + "/floor.yaml", grid) !=
      nav2_map_server::LOAD_MAP_SUCCESS)
    throw std::runtime_error("Map load failed");
  pluginlib::ClassLoader<nav2_core::GlobalPlanner> planners("nav2_core",
                                                            "nav2_core::GlobalPlanner");
  pluginlib::ClassLoader<nav2_core::Controller> controllers("nav2_core", "nav2_core::Controller");
  pluginlib::ClassLoader<nav2_core::GoalChecker> checkers("nav2_core", "nav2_core::GoalChecker");
  rclcpp::NodeOptions options;
  options.use_intra_process_comms(true);
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("controller_server", options);
  auto map = std::make_shared<nav2_costmap_2d::Costmap2DROS>("test_costmap");
  map->set_parameter(rclcpp::Parameter("plugins", std::vector<std::string>{"inflation_layer"}));
  map->declare_parameter("inflation_layer.plugin", "nav2_costmap_2d::InflationLayer");
  map->set_parameter(rclcpp::Parameter("robot_radius", 0.24));
  map->declare_parameter("inflation_layer.inflation_radius", 0.70);
  map->declare_parameter("inflation_layer.cost_scaling_factor", 3.0);
  map->configure();
  auto *cost = map->getCostmap();
  auto &info = grid.info;
  map->getLayeredCostmap()->resizeMap(info.width, info.height, info.resolution,
                                      info.origin.position.x, info.origin.position.y);
  for (size_t i = 0; i < grid.data.size(); ++i)
    cost->getCharMap()[i] = grid.data[i] > 0 ? nav2_costmap_2d::LETHAL_OBSTACLE : 0;

  for (auto &layer : *map->getLayeredCostmap()->getPlugins())
    layer->updateCosts(*cost, 0, 0, info.width, info.height);
  if (cost->getCost(6, 80) != nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE)
    throw std::runtime_error("Missing inflation at west wall");

  auto tf = map->getTfBuffer();
  auto planner = planners.createSharedInstance("nav2_navfn_planner::NavfnPlanner");
  planner->configure(node, "GridBased", tf, map);
  planner->activate();
  const Pose start = pose(spec["start"]);
  const auto path = planner->createPlan(start, pose(spec["goal"]), [] { return false; });
  if (path.poses.size() < 2) throw std::runtime_error("No path");
  auto checker = checkers.createSharedInstance("nav2_controller::SimpleGoalChecker");
  checker->initialize(node, "general_goal_checker", map);
  auto controller = controllers.createSharedInstance("bench::TimedController");
  controller->configure(node, "FollowPath", tf, map);
  controller->activate();
  controller->setPlan(path);
  using Sample = std_msgs::msg::Float64;
  std::vector<double> samples;
  auto sub = node->create_subscription<Sample>(
      "benchmark/controller_ms", 100, [&](const Sample &msg) { samples.push_back(msg.data); });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());

  Perception sensor(*node);
  auto result = bench::compare(sensor, spec, start, pose(spec["goal"]), grid, *map, *planner,
                               *controller, *checker, executor, samples);
  controller->deactivate();
  controller->cleanup();
  planner->deactivate();
  planner->cleanup();
  map->cleanup();
  std::ofstream(folder + "/result.json") << result << std::endl;
  return 0;
}
int main(int argc, char **argv) {
  if (argc < 2) throw std::invalid_argument("Provide the generated scenario directory");
  rclcpp::init(argc, argv);
  int result = check(argv[1]);
  rclcpp::shutdown();
  return result;
}
