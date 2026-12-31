#pragma once
#include <nav2_core/controller.hpp>
#include <nav2_core/global_planner.hpp>
#include "monitor.hpp"
#include "scene.hpp"
#include <nav2_core/controller_exceptions.hpp>
#include <nav2_core/planner_exceptions.hpp>

namespace bench {
using Twist = geometry_msgs::msg::Twist;
using Pose = geometry_msgs::msg::PoseStamped;

// Return integrated displacement, respecting the SDF rate limit until target is reached.
inline double ramp(double &speed, double target, double acceleration, double dt) {
  const double dv = std::clamp(target - speed, -acceleration * dt, acceleration * dt);
  speed += dv;
  return speed * dt - dv * std::abs(dv) / (2 * acceleration);
}

inline Json brake(Chain &chain) {
  sensor_msgs::msg::LaserScan s;
  s.range_min = 0.00001;
  s.range_max = 20;
  s.angle_increment = 0.0175;
  s.angle_min = -0.07;
  s.angle_max = 0.07;
  Twist demand;
  demand.linear.x = 0.46;
  Json readings;
  auto probe = [&](const char *name, double d, double age = 0.) {
    s.ranges.assign(9, d + 0.064);
    chain.scan(s, age);
    auto v = chain.tick(demand);
    readings[name] = {{"in", chain.smoothed.linear.x}, {"out", v.linear.x},
                      {"action", chain.state.action_type}, {"zone", chain.state.polygon_name}};
  };
  for (int i = 0; i < 10; ++i) probe("clear", 2);
  probe("approach", 0.60);
  probe("stop", 0.27);
  probe("release", 2);
  probe("stale", 2, 1.1);
  probe("fresh", 2);

  // A sparse stationary target first seen at 0.36 m. Two returns suffice
  // for Stop but cannot trigger the six-point Approach. Hold each scan 200 ms.
  double x = 0, speed = 0.46, origin = 0;
  s.angle_min = -0.00875;
  s.angle_max = 0.00875;
  for (int k = 0; k < 30 && speed > 0; ++k) {
    if (k % 4 == 0) {
      origin = x - 0.064;
      s.ranges.assign(2, 0.36 - origin);
      chain.scan(s);
    }
    const auto v = chain.tick(demand, origin - x);
    if (!v.linear.x && !readings.contains("first_zero_s")) readings["first_zero_s"] = k * 0.05;
    x += ramp(speed, v.linear.x, 1., 0.05);
    if (speed == 0) readings["rest_tick_s"] = (k + 1) * 0.05;
  }
  readings["travel_m"] = x;
  readings["remaining_m"] = 0.36 - radius - x;
  return readings;
}

inline Json exercise(const Json &spec, Pose current, const Pose &goal,
                     const nav_msgs::msg::OccupancyGrid &grid,
                     nav2_costmap_2d::Costmap2DROS &map, nav2_core::GlobalPlanner &planner,
                     nav2_core::Controller &controller, nav2_core::GoalChecker &checker,
                     rclcpp::Executor &executor, std::vector<double> &samples) {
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
  for (int k = 0; ; ++k) {
    const double t = k * 0.05;
    auto f = scene(spec, t, {p.x, p.y}, yaw);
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
          row["terminal_stop"] = {{"mover", i}, {"lead_s", t - stop->stamp},
              {"speed_at_stop_mps", stop_speed}, {"terminal_speed_mps", speed.linear.x},
              {"robot_displacement_m", distance(stop->robot, f.robot)},
              {"gap_robot_fixed_m", distance(stop->robot, f.movers[i]) - envelope},
              {"gap_mover_fixed_m", distance(f.robot, stop->movers[i]) - envelope}};
        }
      }
      return row;
    }
    if (k % 4 == 0) {
      heading = yaw;
      laser = {p.x - 0.064 * std::cos(yaw), p.y - 0.064 * std::sin(yaw)};
      auto scan = rays(spec, f, laser);
      chain.scan(scan);
      // A shared 2-D snapshot from the static prior and visible scan endpoints.
      // No mover identity, script or pose is supplied to any plugin.
      for (size_t i = 0; i < grid.data.size(); ++i)
        cost->getCharMap()[i] = grid.data[i] > 0 ? nav2_costmap_2d::LETHAL_OBSTACLE : 0;
      for (size_t i = 0; i < scan.ranges.size(); ++i) {
        double a = yaw + i * scan.angle_increment, r = scan.ranges[i];
        unsigned int x, y;
        if (r <= 2.5 && cost->worldToMap(laser.x + r * std::cos(a), laser.y + r * std::sin(a), x, y))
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
