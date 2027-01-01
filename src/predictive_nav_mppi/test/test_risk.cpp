#include <gtest/gtest.h>

#include <nav2_mppi_controller/critic_function.hpp>
#include <pluginlib/class_loader.hpp>
#include <tf2_ros/buffer.hpp>

#include "encounter.hpp"

namespace {
using namespace predictive;
constexpr int64_t start = 1000000000;
Forecast crossing(int64_t origin = start) {
  Forecast msg;
  msg.header.frame_id = "map";
  msg.header.stamp = msg.source_stamp = rclcpp::Time(origin);
  msg.step = rclcpp::Duration::from_seconds(.05);
  auto &o = msg.obstacles.emplace_back();
  o.radius = .26;
  o.last_observation = msg.source_stamp;
  for (int i = 1; i <= 56; i++) {
    auto &s = o.samples.emplace_back();
    s.stamp = rclcpp::Time(origin + i * 50000000LL);
    s.center.x = 1;
    s.center.y = (i - 20) * .05;
  }
  return msg;
}
Batch prepare(const Forecast &f, int64_t t = start, Transform tf = {}) {
  Batch b;
  b.reset(56, .05, {});
  b.align(f, t, .05, {}, tf, true);
  return b;
}

TEST(Risk, InterpolateAbsoluteTimeRotateCovarianceAndDropTail) {
  auto f = crossing();
  for (auto &s : f.obstacles.front().samples) s.covariance = {.01, .003, .003, .04};
  auto b = prepare(f, start + 25000000, {2, 3, 0, 1});
  ASSERT_EQ(b.entries.size(), 55u);
  auto q = b.entries.front().kernel;
  EXPECT_NEAR(q.x, 2.925, 1e-6);
  EXPECT_NEAR(q.y, 4., 1e-6);
  EXPECT_GT(q.b, 0);
  EXPECT_GT(q(q.x + .3, q.y), q(q.x, q.y + .3));
  EXPECT_EQ(b.entries.back().step, 54u);
  b.reset(28, .1, {});
  b.align(f, start, .1, {}, {}, true);
  ASSERT_EQ(b.entries.size(), 28u);
  EXPECT_FLOAT_EQ(b.entries[9].kernel.y, 0);
}

TEST(Risk, FootprintAndUncertainty) {
  auto f = crossing();
  auto q = prepare(f).entries.at(19).kernel;
  EXPECT_NEAR(q(1.5, 0) / q(1, 0), std::exp(-1.), 1e-6);
  for (auto &s : f.obstacles.front().samples) s.covariance = {.125, 0, 0, .125};
  auto u = prepare(f).entries.at(19).kernel;
  EXPECT_NEAR(u.peak / q.peak, .5, 1e-6);
  EXPECT_GT(u(2, 0), q(2, 0));
  f.obstacles.front().radius = .5;
  EXPECT_GT(prepare(f).entries.at(19).kernel(1.5, 0), u(1.5, 0));
}

TEST(Risk, CrossingTimingApproachAndSimultaneousTracks) {
  auto f = crossing();
  auto b = prepare(f);
  float x[112], y[112] = {}, cost[2] = {};
  for (int i = 0; i < 56; i++) {
    x[i] = (i + 1) * .05;
    x[i + 56] = x[i] * .2;
  }
  b.score(x, y, cost, 2, 1);
  EXPECT_GT(cost[0], cost[1]);
  auto approach = f.obstacles.front();
  approach.id = 2;
  for (int i = 0; i < 56; i++) {
    approach.samples[i].center.x = 2. - (i + 1) * .05;
    approach.samples[i].center.y = 0;
  }
  f.obstacles.push_back(approach);
  float both[2] = {};
  prepare(f).score(x, y, both, 2, 1);
  EXPECT_GT(both[0], cost[0]);
  Grid g;
  g.build(b, 0, 0);
  EXPECT_NEAR(g.at(1, -.95), b.entries.front().kernel.peak, 1e-5);
  EXPECT_GT(g.at(1, 0), g.at(-1, 0));
}

TEST(Risk, InvalidMissingAndExpired) {
  auto f = crossing();
  EXPECT_TRUE(prepare(Forecast{}).entries.empty());
  EXPECT_TRUE(prepare(f, start - 1).entries.empty());
  EXPECT_TRUE(prepare(f, start + 150000001).entries.empty());
  f.obstacles[0].coasting = true;
  f.obstacles[0].last_observation = rclcpp::Time(300000000LL);
  EXPECT_FALSE(prepare(f).entries.empty());
  EXPECT_TRUE(prepare(f, start + 1).entries.empty());
  f = crossing();
  auto &p = f.obstacles[0].samples[0];
  p.covariance = {1, 2, 2, 1};
  EXPECT_TRUE(prepare(f).entries.empty());
  p.covariance = {1, 0, 0, 1};
  p.center.x = NAN;
  EXPECT_TRUE(prepare(f).entries.empty());
  p.center.x = 1;
  p.stamp = f.header.stamp;
  EXPECT_TRUE(prepare(f).entries.empty());
}

TEST(Risk, SingularAndDiffuseCovariances) {
  auto f = crossing();
  for (auto &p : f.obstacles.front().samples) p.covariance = {1., 1., 1., 1.};
  auto q = prepare(f).entries.at(0).kernel;
  EXPECT_GT(q(q.x + .5, q.y + .5), q(q.x + .5, q.y - .5));
  for (auto &p : f.obstacles.front().samples) p.covariance = {1.e6, 0., 0., 1.e6};
  auto diffuse = prepare(f).entries.at(0).kernel;
  EXPECT_GT(diffuse.peak, 0);
  EXPECT_LT(diffuse.peak, 1.e-6);
}

TEST(Risk, BriefConflictSurvivesTemporalAveraging) {
  auto f = crossing();
  auto b = prepare(f);
  float x[56] = {}, y[56] = {}, cost = 0;
  // Distant throughout the horizon except one overlap at column 19.
  std::fill_n(x, 56, 10.f);
  x[19] = 1;
  b.score(x, y, &cost, 1, 1);
  EXPECT_GT(cost, .5);
  EXPECT_LT(cost, .55);
  x[19] = 10;
  cost = 0;
  b.score(x, y, &cost, 1, 1);
  EXPECT_NEAR(cost, 0., 1e-6);
}

TEST(Risk, OncomingPrefersConsistentSideAndParallelExit) {
  auto f = crossing();
  for (int i = 0; i < 56; ++i) {
    auto &p = f.obstacles[0].samples[i].center;
    p.x = 1.6 - .02 * (i + 1);
    p.y = 0;
  }
  auto b = prepare(f);
  b.guide(0, 0, 1, 0, .4, .05);
  ASSERT_EQ(b.passes.size(), 1u);
  EXPECT_NEAR(b.passes.front().step, 39, 1);
  float x[224] = {}, y[224] = {}, yaw[224] = {}, cost[4] = {};
  for (int i = 0; i < 56; ++i) {
    float shift = std::min(.65f, .015f * (i + 1));
    y[i] = -shift;
    y[56 + i] = shift;
    y[112 + i] = -shift;
    yaw[112 + i] = 1.57f;
  }
  b.score(x, y, cost, 4, 1, yaw);
  EXPECT_LT(cost[0], cost[1]);
  EXPECT_LT(cost[0], cost[2]);
  EXPECT_LT(cost[0], cost[3]);
  b.guide(0, .35, 1, 0, .4, .05);
  ASSERT_EQ(b.passes.size(), 1u);
  EXPECT_GT(b.passes.front().ny, 0);
}

TEST(Risk, MirroredOncomingTracksPreferTheShorterLateralEscape) {
  for (float lateral : {-.15f, -.03f, .03f, .15f}) {
    auto f = crossing();
    for (int i = 0; i < 56; ++i) {
      auto &p = f.obstacles[0].samples[i].center;
      p.x = 1.6 - .02 * (i + 1);
      p.y = lateral;
    }
    auto b = prepare(f);
    b.guide(0, 0, 1, 0, .4, .05);
    ASSERT_EQ(b.passes.size(), 1u);
    EXPECT_LT(b.passes.front().ny * lateral, 0);
    float x[112] = {}, y[112] = {}, cost[2] = {};
    for (int i = 0; i < 56; ++i) {
      y[i] = std::copysign(.012f * (i + 1), -lateral);
      y[56 + i] = -y[i];
    }
    b.score(x, y, cost, 2, 1);
    EXPECT_LT(cost[0], cost[1]);
  }
}

TEST(Risk, CrossingYieldsAndRecedingOrStoppedTracksHaveNoSidePreference) {
  auto f = crossing();
  auto b = prepare(f);
  b.guide(.5, 0, 1, 0, .4, .05);
  ASSERT_EQ(b.passes.size(), 2u);
  EXPECT_LT(b.passes.front().ny, 0);
  EXPECT_LT(b.passes.back().nx, 0);
  b.guide(.5, -2, 1, 0, .4, .05);
  EXPECT_TRUE(b.passes.empty());
  for (auto &p : f.obstacles.front().samples) p.center.y = 0;
  b = prepare(f);
  b.guide(.5, 0, 1, 0, .4, .05);
  EXPECT_TRUE(b.passes.empty());
  EXPECT_FALSE(b.entries.empty());
}

TEST(Risk, CrossingReservesTheTrailingSideBeforeClosestApproach) {
  for (int direction : {-1, 1}) {
    auto f = crossing();
    for (auto &point : f.obstacles.front().samples) point.center.y *= direction;
    auto b = prepare(f);
    b.guide(0, 0, 1, 0, .4, .05);
    ASSERT_FALSE(b.passes.empty());
    EXPECT_NEAR(b.passes.front().step, 19, 1);
    EXPECT_LT(b.passes.front().ny * direction, 0);
    b.guide(-10, 0, 1, 0, .4, .05);
    EXPECT_TRUE(b.passes.empty());
  }
}

TEST(Risk, OnlyPreferOpeningsWithClearApproach) {
  for (bool blocked : {false, true}) {
    Batch b;
    b.passes.push_back({40, 1, 0, 0, 1, .75, 1, 0, 1, true});
    b.openings(0, 0, 1, 0, 1, .05, [blocked](float x, float y) {
      return (y < .5f && (!blocked || x < .3f)) || x >= .6f;
    });
    EXPECT_EQ(b.passes[0].opening_weight > 0, !blocked);
    if (!blocked) EXPECT_NEAR(b.passes[0].opening_x, .6, .051);
  }
}

TEST(Risk, StallRequiresSustainedConstraintAndResetsOnMotionOrTimeJump) {
  Stall s;
  auto update = [&](int t, double x, bool blocked = true) {
    return s.update(t, x, 0, .05, 10, blocked);
  };
  EXPECT_FALSE(update(1, 0));
  EXPECT_FALSE(update(9, .01));
  EXPECT_TRUE(update(11, .01));
  EXPECT_FALSE(update(12, .06));
  EXPECT_FALSE(update(30, .06));
  EXPECT_FALSE(update(1, .06));
  EXPECT_FALSE(update(10, .06, false));
  EXPECT_FALSE(update(11, .06));
  EXPECT_TRUE(update(21, .06));
}

using Point = Encounter::Point;
Batch approach() {
  auto msg = crossing();
  auto &o = msg.obstacles[0];
  o.id = 9;
  for (size_t i = 0; i < o.samples.size(); ++i) {
    o.samples[i].center.x = 6. - .025 * i;
    o.samples[i].center.y = .05;
  }
  return prepare(msg);
}
bool aisle(Point p) { return p.x > -1.9f && (p.x <= -1.f || std::abs(p.y) < .45f); }
TEST(Encounter, RequiresClosingTrackAndClearRearAndSideRoute) {
  Batch b = approach();
  auto run = [&](auto free) {
    Encounter e;
    return e.update(b, start, {0, 0}, {1, 0}, .05, .4, .35, .05, .49, free);
  };
  EXPECT_TRUE(run(aisle));
  EXPECT_FALSE(run([](Point) { return true; }));
  EXPECT_FALSE(run([](Point p) { return aisle(p) && p.x > -.6f; }));
  EXPECT_FALSE(run([](Point p) { return aisle(p) || p.x > .5f; }));
  EXPECT_FALSE(run([](Point p) { return aisle(p) && std::abs(p.y) < .9f; }));
  b.entries.front().coasting = true;
  EXPECT_FALSE(run(aisle));
  b.entries.front().coasting = false;
  b.entries.back().kernel.x = 7;
  EXPECT_FALSE(run(aisle));
  b = prepare(crossing());
  EXPECT_FALSE(run(aisle));
}
TEST(Encounter, FavorsRetreatAndReleasesOnLossOrBlockage) {
  Batch b = approach();
  Encounter e;
  auto update = [&](auto free) {
    return e.update(b, start, {0, 0}, {1, 0}, .05, .4, .35, .05, .49, free);
  };
  ASSERT_TRUE(update(aisle));
  EXPECT_LT(e.bay.y, 0);
  float x[] = {-.1, -.2, -.3, -.4, .1, .2, .3, .4}, y[8] = {}, cost[2] = {};
  e.score(x, y, cost, 2, 4, {0, 0}, .49, 60, aisle);
  EXPECT_LT(cost[0], cost[1]);
  EXPECT_FALSE(update([](Point p) { return p.x > -.2f; }));
  ASSERT_TRUE(update(aisle));
  b.entries.front().id++;
  EXPECT_FALSE(update(aisle));
  ASSERT_TRUE(update(aisle));
  b.reset(56, .05, {});
  EXPECT_FALSE(update(aisle));
}

TEST(Encounter, RotatedAisleAndMultipleTracks) {
  auto b = approach();
  for (auto &entry : b.entries) {
    auto &q = entry.kernel;
    const auto x = q.x;
    q.x = -q.y;
    q.y = x;
  }
  Encounter e;
  auto update = [&]() {
    return e.update(b, start, {0, 0}, {0, 1}, .05, .4, .35, .05, .49,
                    [](Point p) { return aisle({p.y, -p.x}); });
  };
  ASSERT_TRUE(update());
  EXPECT_GT(e.bay.x, 0);
  EXPECT_LT(e.bay.y, 0);
  b.track_ends.push_back(b.entries.size());
  EXPECT_FALSE(update());
}

TEST(Encounter, RejoinOnlyAfterEnteringRefugeAndStalling) {
  auto b = approach();
  Encounter e;
  ASSERT_TRUE(e.update(b, start, {0, 0}, {1, 0}, .05, .4, .35, .05, .49, aisle));
  float x[4] = {}, y[4] = {};
  auto cost = [&](bool stalled, bool open, int64_t now = start) {
    float result = 0;
    e.resume(now, e.bay, stalled, [open](Point) { return open; }, x, y, &result, 1, 4, .49, 60);
    return result;
  };
  EXPECT_EQ(cost(true, true), 0);
  ASSERT_TRUE(e.update(b, start, e.bay, {1, 0}, .05, .4, .35, .05, .49, aisle));
  EXPECT_EQ(cost(false, true), 0);
  EXPECT_EQ(cost(true, false), 0);
  EXPECT_GT(cost(true, true), 0);
  EXPECT_EQ(cost(true, true, start - 1), 0);
  EXPECT_EQ(cost(true, true), 0);
}

TEST(Timing, TriangularAndCruisingDuration) {
  using Motion = Encounter::Motion;
  EXPECT_EQ(Motion::travel(0, .4, 1, 1), 0);
  EXPECT_NEAR(Motion::travel(.04, .4, 1, 1), .4, 1e-5);
  EXPECT_NEAR(Motion::travel(1, .4, 1, 1), 2.9, 1e-5);
  EXPECT_NEAR(Motion::travel(1, .4, 1, 2), 2.8, 1e-5);
}
TEST(Timing, HeadingReverseBrakingAndAngularMomentum) {
  Encounter::Motion m{1, 1, 1.9, 2};
  EXPECT_LT(m.duration({-1, 0}, .35, true), m.duration({-1, 0}, .35));
  auto aligned = m.duration({1, 0}, .4);
  m.yaw = M_PI_2;
  EXPECT_GT(m.duration({1, 0}, .4), aligned);
  m.yaw = 0;
  m.v = -.3;
  EXPECT_GT(m.duration({1, 0}, .4), aligned);
  m.w = .6;
  EXPECT_LT(m.duration({0, 1}, .4), m.duration({0, -1}, .4));
  m.brake = 0;
  EXPECT_FALSE(m.valid());
}
TEST(Timing, SameSpaceDifferentArrivalDeadlines) {
  Encounter e;
  e.motion = {1, 1, 1.9, 2};
  auto b = approach();
  Point target;
  float required;
  auto test = [&](float speed, float angle, bool clear) {
    e.motion.yaw = angle;
    return e.timedPass(
        b, {0, 0}, {1, 0}, {0, 1}, 3, .5, 0, 0, .75, speed, .05, .05,
        [clear](Point, Point z) { return clear && z.y > 0; }, target, required);
  };
  EXPECT_TRUE(test(.4, M_PI_2, true));
  EXPECT_GT(target.y, .75);
  EXPECT_FALSE(test(.1, M_PI_2, true));
  EXPECT_FALSE(test(.4, -M_PI_2, true));
  EXPECT_FALSE(test(.4, M_PI_2, false));
}
TEST(Timing, DirectWaitHasBoundedTargetAndReentry) {
  auto b = approach();
  for (auto &entry : b.entries) entry.kernel.x -= 2.5f;
  Encounter e;
  e.motion = {1, 1, 1.9, 2};
  auto free = [](Point p) { return p.y < .1f; };
  auto run = [&](Point p) {
    return e.update(b, start, p, {1, 0}, .05, .4, .35, .05, .49, free);
  };
  ASSERT_TRUE(run({0, 0}));
  ASSERT_TRUE(e.lateral_hold);
  EXPECT_LT(e.bay.y, -.7f);
  EXPECT_FLOAT_EQ(e.corner.y, 0);
  Point bay = e.bay;
  ASSERT_TRUE(run(bay));
  EXPECT_FLOAT_EQ(e.bay.y, bay.y);
  EXPECT_TRUE(e.returning);
  float x[] = {bay.x, bay.x + .98f}, y[] = {bay.y, bay.y * .2f}, costs[2] = {};
  e.resume(start, bay, true, free, x, y, costs, 2, 1, .49, 60);
  EXPECT_LT(costs[1], costs[0]);
}
TEST(Timing, RetreatDependsOnTurnRate) {
  auto b = approach();
  auto run = [&](float omega) {
    Encounter e;
    e.motion = {1, 1, omega, 2};
    return e.update(b, start, {0, 0}, {1, 0}, .05, .4, .35, .05, .49, aisle);
  };
  EXPECT_TRUE(run(1.9));
  EXPECT_FALSE(run(.1));
}
TEST(Timing, NoNewDecisionOnCoastingOrReceding) {
  auto b = approach();
  Encounter e;
  e.motion = {1, 1, 1.9, 2};
  auto run = [&] { return e.update(b, start, {0, 0}, {1, 0}, .05, .4, .35, .05, .49, aisle); };
  b.entries.front().coasting = true;
  EXPECT_FALSE(run());
  b.entries.front().coasting = false;
  b.entries.back().kernel.x = 7;
  EXPECT_FALSE(run());
}

TEST(Risk, FullBatch) {
  auto b = prepare(crossing());
  std::vector<float> x(112000, 1), y(112000, 0), cost(2000, 0);
  for (int i = 0; i < 10; i++) b.score(x.data(), y.data(), cost.data(), 2000, 1);
  EXPECT_GT(cost.back(), 0);
  EXPECT_FLOAT_EQ(cost.front(), cost.back());
  EXPECT_LE(cost.front(), 10);
}

TEST(Plugin, LoadTransformAndDisable) {
  rclcpp::init(0, nullptr);
  {
    pluginlib::ClassLoader<mppi::critics::CriticFunction> loader("nav2_mppi_controller",
                                                                 "mppi::critics::CriticFunction");
    rclcpp::NodeOptions options;
    options.use_intra_process_comms(true);
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("risk_test", options);
    auto map = std::make_shared<nav2_costmap_2d::Costmap2DROS>("risk_map");
    map->set_parameter(rclcpp::Parameter("plugins", std::vector<std::string>{"inflation_layer"}));
    map->declare_parameter("inflation_layer.plugin", "nav2_costmap_2d::InflationLayer");
    map->configure();
    geometry_msgs::msg::TransformStamped tf;
    tf.header.frame_id = map->getGlobalFrameID();
    tf.child_frame_id = "sensor_fixed";
    tf.transform.translation.x = -1;
    tf.transform.rotation.w = 1;
    ASSERT_TRUE(map->getTfBuffer()->setTransform(tf, "test", true));
    auto pub = node->create_publisher<Forecast>("predicted_obstacles", 1);
    pub->on_activate();
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(node->get_node_base_interface());
    mppi::models::State state;
    mppi::models::Path path;
    mppi::models::Trajectories trajectories;
    trajectories.reset(2, 56);
    // Separate two stationary test positions. The transformed forecast
    // should penalize the origin, the untransformed one the point at x=1.
    for (size_t k = 0; k < 56; ++k) trajectories.x(1, k) = 1.f;
    geometry_msgs::msg::Pose goal;
    xt::xtensor<float, 1> costs = {3.f, 3.f};
    float dt = .05;
    mppi::CriticData data{state, trajectories, path,    goal, costs, dt,
                          false, nullptr,      nullptr, {},   {}};
    for (bool enabled : {false, true}) {
      std::string name = enabled ? "FollowPath.On" : "FollowPath.Off";
      node->declare_parameter(name + ".enabled", enabled);
      mppi::ParametersHandler params(node);
      auto critic = loader.createSharedInstance("mppi::critics::PredictiveRiskCritic");
      critic->on_configure(node, "FollowPath", name, map, &params);
      critic->score(data);
      EXPECT_FLOAT_EQ(costs(0), 3);
      auto msg = crossing(node->now().nanoseconds());
      for (auto &point : msg.obstacles.front().samples) point.center.y = 0;
      msg.header.frame_id = "unknown";
      pub->publish(msg);
      exec.spin_some();
      critic->score(data);
      EXPECT_FLOAT_EQ(costs(0), 3);
      msg.header.frame_id = "sensor_fixed";
      pub->publish(msg);
      exec.spin_some();
      critic->score(data);
      if (enabled)
        EXPECT_GT(costs(0), costs(1));
      else
        EXPECT_EQ(costs(0), 3);
      EXPECT_FALSE(data.fail_flag);
      auto old = costs(0);
      msg.obstacles.clear();
      pub->publish(msg);
      exec.spin_some();
      critic->score(data);
      EXPECT_EQ(costs(0), old);
    }
    {
      const std::string name = "FollowPath.Guarded";
      node->declare_parameter(name + ".clearance_guard", true);
      node->declare_parameter(name + ".robot_radius", .24);
      mppi::ParametersHandler params(node);
      auto critic = loader.createSharedInstance("mppi::critics::PredictiveRiskCritic");
      critic->on_configure(node, "FollowPath", name, map, &params);
      auto clock = node->get_clock();
      ASSERT_EQ(rcl_enable_ros_time_override(clock->get_clock_handle()), RCL_RET_OK);
      path.reset(2);
      path.x(1) = .5;
      goal.position.x = 2;
      for (size_t k = 0; k < 56; ++k) trajectories.x(1, k) = .5f * (k + 1) / 56;
      for (int i = 0; i <= 3; ++i) {
        ASSERT_EQ(rcl_set_ros_time_override(clock->get_clock_handle(), start * (1 + i)),
                  RCL_RET_OK);
        costs.fill(0);
        critic->score(data);
        if (i < 3) EXPECT_FLOAT_EQ(costs(0), costs(1));
      }
      EXPECT_GT(costs(0), costs(1));
      state.pose.pose.position.x = .1;
      costs.fill(0);
      critic->score(data);
      EXPECT_FLOAT_EQ(costs(0), costs(1));
      ASSERT_EQ(rcl_disable_ros_time_override(clock->get_clock_handle()), RCL_RET_OK);
    }
    node->declare_parameter("FollowPath.Invalid.decay_time", -1.0);
    mppi::ParametersHandler params(node);
    auto invalid = loader.createSharedInstance("mppi::critics::PredictiveRiskCritic");
    EXPECT_THROW(invalid->on_configure(node, "FollowPath", "FollowPath.Invalid", map, &params),
                 std::invalid_argument);
    map->cleanup();
  }
  rclcpp::shutdown();
}
}  // namespace
