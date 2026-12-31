// Exercise installed Nav2 plugins on the surveyed grid, without Gazebo or live sensors.
#include "stage1.hpp"
#include <fstream>
#include <iostream>
#include <nav2_core/controller.hpp>
#include <nav2_core/global_planner.hpp>
#include <nav2_map_server/map_io.hpp>
#include <pluginlib/class_loader.hpp>
#include <std_msgs/msg/float64.hpp>
#include <nlohmann/json.hpp>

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


int check(const std::string &folder, const std::string &mode) {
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

  if (mode == "--brake") {
    Chain chain(map->getRobotFootprint());
    const auto result = bench::brake(chain);
    std::cout << "BRAKE " << result << std::endl;
    map->cleanup();
    return 0;
  }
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
  if (mode == "--stage1") {
    auto result = bench::exercise(spec, start, pose(spec["goal"]), grid, *map, *planner,
                                  *controller, *checker, executor, samples);
    std::cout << "STAGE1 " << result << std::endl;
    controller->deactivate();
    controller->cleanup();
    planner->deactivate();
    planner->cleanup();
    map->cleanup();
    return 0;
  }
  // Ideal planar integration checks the plugin feedback loop in isolation.
  // This fixture has no sensors, moving obstacles, action server or physics.
  Pose current = start;
  const auto goal = pose(spec["goal"]);
  geometry_msgs::msg::Twist command;
  double yaw = spec["start"][2];
  constexpr double dt = 0.05;
  int steps = 0;
  bool reached = false;
  while (steps < 1000) {
    if (checker->isGoalReached(current.pose, goal.pose, command)) {
      reached = true;
      break;
    }
    command = controller->computeVelocityCommands(current, command, checker.get()).twist;
    if (!std::isfinite(command.linear.x) || !std::isfinite(command.angular.z))
      throw std::runtime_error("Invalid command");
    auto &p = current.pose.position;
    double mid = yaw + command.angular.z * dt / 2;
    p.x += command.linear.x * dt * std::cos(mid);
    p.y += command.linear.x * dt * std::sin(mid);
    yaw += command.angular.z * dt;
    current.pose.orientation.z = std::sin(yaw / 2);
    current.pose.orientation.w = std::cos(yaw / 2);
    unsigned int x, y;
    if (!cost->worldToMap(p.x, p.y, x, y) ||
        cost->getCost(x, y) >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE)
      throw std::runtime_error("Entered an inflated obstacle");
    executor.spin_some();
    ++steps;
  }
  std::sort(samples.begin(), samples.end());
  std::cout << "CHECK "
            << nlohmann::json{{"poses", path.poses.size()},
                              {"steps", steps},
                              {"samples", samples.size()},
                              {"reached", reached},
                              {"p95_ms", samples.at(std::ceil(samples.size() * 0.95) - 1)},
                              {"end_xy", {current.pose.position.x, current.pose.position.y}}}
            << std::endl;
  controller->deactivate();
  controller->cleanup();
  planner->deactivate();
  planner->cleanup();
  map->cleanup();
  return samples.size() == static_cast<size_t>(steps) && reached ? 0 : 1;
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  int result = check(argv[1], argc > 2 ? argv[2] : "");
  rclcpp::shutdown();
  return result;
}
