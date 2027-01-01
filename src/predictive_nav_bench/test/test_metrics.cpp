#include "metrics.hpp"
#include <gtest/gtest.h>
namespace bench {
const Json spec = Json::parse(R"({
  "walls":[[0,2,6,1]],"goal":[3,4,0],"timeout":30,
  "movers":[{"x":0,"y":1,"end_x":0,"end_y":-1,"radius":0.26,"speed":0.5,"delay":1.0}]
})");

TEST(Motion, DelayedRampPauseTurnAndStop) {
  Json m = {{"delay", 1.0}, {"segments", {{2, 0, 0, 0, 1}, {1, 0, 0, 0, 0},
                                          {3, -1, 0, -1, 0}}}};
  EXPECT_DOUBLE_EQ(velocity(m, .5).y, 0);
  EXPECT_DOUBLE_EQ(velocity(m, 2).y, .5);
  EXPECT_DOUBLE_EQ(velocity(m, 3).y, 0);
  EXPECT_DOUBLE_EQ(velocity(m, 4).x, -1);
  EXPECT_DOUBLE_EQ(velocity(m, 7).x, 0);
}

TEST(Geometry, SignedDistanceToEdgesAndCorners) {
  Json box = {0, 0, 2, 2};
  EXPECT_NEAR(wallGap({0, 0}, box), -1.24, 1e-8);
  EXPECT_NEAR(wallGap({2, 0}, box), 0.76, 1e-8);
  EXPECT_NEAR(wallGap({1.3, 1.4}, box), 0.26, 1e-8);
}
TEST(Geometry, MovingContactOverridesActionAndTimeout) {
  Metrics m;
  m.observe({0, {0, 0}, 0, {{0, 1}}}, spec);
  EXPECT_NEAR(m.gap, 0.5, 1e-8);
  m.observe({0.1, {0, 0}, 0, {{0, 0.49}}}, spec);
  EXPECT_EQ(outcome(m, spec, 30, "succeeded"), "collision");
  EXPECT_TRUE(m.report("collision", 30)["collision"].get<bool>());
}
TEST(Recording, DistancesAndStatistics) {
  Metrics m;
  m.observe({1, {0, 0}, 0, {{0, 1}}}, spec);
  m.observe({1, {1, 0}, 0, {{0, 1}}}, spec);
  m.observe({1.1, {3, 4}, 2 * M_PI, {{0, -1}}}, spec);
  m.calls = {4, 2, 6, 60};
  m.recovery_times = {3, 4};
  auto status = outcome(m, spec, 8, "succeeded");
  ASSERT_EQ(status, "success");
  auto result = m.report(status, 8);
  EXPECT_EQ(result.at("completion_s"), 8);
  EXPECT_EQ(result.at("path_length_m"), 5);
  EXPECT_EQ(result.at("controller_mean_ms"), 18);
  EXPECT_EQ(result.at("controller_p95_ms"), 60);
  EXPECT_EQ(result.at("calls_over_50ms"), 1);
  EXPECT_EQ(result.at("recovery_times_s").size(), 2u);
  EXPECT_EQ(result.at("truth_samples"), 2);
  EXPECT_EQ(result.at("mover_displacement_m")[0], 2);
}
TEST(Recording, NoFalseSuccess) {
  Metrics m;
  EXPECT_EQ(outcome(m, spec, 1, "succeeded"), "invalid");
  m.observe({1, {0, 0}, 0, {{0, 1}}}, spec);
  EXPECT_EQ(outcome(m, spec, 1, "succeeded"), "goal_miss");
  EXPECT_EQ(outcome(m, spec, 1, "aborted"), "aborted");
  EXPECT_EQ(outcome(m, spec, 30, ""), "timeout");
  EXPECT_TRUE(m.report("timeout", 30)["completion_s"].is_null());
}
TEST(Scenario, FinitePass) {
  auto m = spec["movers"][0];
  EXPECT_DOUBLE_EQ(velocity(m, 0.99).y, 0);
  EXPECT_DOUBLE_EQ(velocity(m, 1).y, -0.5);
  EXPECT_DOUBLE_EQ(velocity(m, 4.99).x, 0);
  EXPECT_DOUBLE_EQ(velocity(m, 5).y, 0);
}
}  // namespace bench
