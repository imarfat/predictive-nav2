#include "predictive_nav_prediction/predictor.hpp"
#include <gtest/gtest.h>
#include <Eigen/Cholesky>
#include <cmath>

namespace prediction {
namespace {
constexpr Time dt = 200000000;
State moving(Time t, Vec v = {1, 0}, uint64_t id = 1) {
  return {id, {2, -1}, v, .01 * Eigen::Matrix4d::Identity(), .25, t, false};
}

TEST(Prediction, GridAgeAndFullCovariance) {
  Predictor p;
  auto tr = moving(0, {1, -2});
  tr.covariance(0, 3) = tr.covariance(3, 0) = .004;
  tr.covariance(0, 2) = tr.covariance(2, 0) = .002;
  tr.covariance(2, 3) = tr.covariance(3, 2) = -.001;
  p.update(0, {tr});
  auto out = p.forecast(dt);
  ASSERT_EQ(out.size(), 1u);
  const auto& path = out.front();
  EXPECT_DOUBLE_EQ(path.radius, .25);
  ASSERT_EQ(path.samples.size(), 56u);
  for (int k = 1; k <= 56; k++) {
    auto& s = path.samples[k - 1];
    EXPECT_EQ(s.stamp, dt + k * 50000000LL);
    double t = .2 + k * .05;
    EXPECT_TRUE(s.center.isApprox(tr.position + t * tr.velocity));
    EXPECT_NEAR(s.covariance(0, 0), .01 + .004 * t + .01 * t * t + .2 * t * t * t / 3, 1e-10);
    EXPECT_NEAR(s.covariance(0, 1), .004 * t - .001 * t * t, 1e-10);
    EXPECT_DOUBLE_EQ(s.covariance(1, 0), s.covariance(0, 1));
  }
}

TEST(Prediction, CoastingDoesNotDoubleCountElapsedTime) {
  Predictor p;
  auto tr = moving(0);
  tr.coasting = true;
  p.update(2 * dt, {tr});
  auto out = p.forecast(3 * dt);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_TRUE(out[0].coasting);
  EXPECT_EQ(out[0].observed, 0);
  EXPECT_NEAR(out[0].samples[0].center.x(), 2.25, 1e-10);
  EXPECT_FALSE(p.forecast(700000000).empty());
  EXPECT_TRUE(p.forecast(700000001).empty());
  EXPECT_TRUE(p.forecast(dt).empty());
}

TEST(Prediction, SnapshotReplacementAndOrdering) {
  Predictor p;
  auto a = moving(dt);
  ASSERT_TRUE(p.update(dt, {a, a, moving(dt, {0, 0}, 7)}));
  EXPECT_FALSE(p.update(dt, {}));
  EXPECT_FALSE(p.update(0, {}));
  auto out = p.forecast(dt);
  ASSERT_EQ(out.size(), 2u);
  EXPECT_EQ(out[1].id, 7u);
  EXPECT_TRUE(out[1].samples.back().center.isApprox(a.position));
  EXPECT_GT(out[1].samples.back().covariance.trace(), out[1].samples.front().covariance.trace());
  p.update(2 * dt, {});
  EXPECT_TRUE(p.forecast(2 * dt).empty());
  p.reset();
  EXPECT_TRUE(p.update(0, {moving(0)}));
}

TEST(Prediction, InvalidDataAndLimits) {
  Config c;
  c.steps = 0;
  EXPECT_THROW(Predictor{c}, std::invalid_argument);
  c.steps = 4;
  c.step = 100000000;
  Predictor p(c);
  auto a = moving(0), b = a, d = a, e = a;
  a.position.x() = NAN;
  b.covariance(2, 2) = -1;
  d.observed = dt;
  e.radius = 0;
  p.update(0, {a, b, d, e, moving(0, {.5, .1}, 9)});
  auto out = p.forecast(0);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(out[0].id, 9u);
  EXPECT_EQ(out[0].samples.size(), 4u);
  EXPECT_EQ(out[0].samples.back().stamp, 400000000);
}

TEST(Prediction, SignedTurnAndIndependentIds) {
  Predictor p;
  for (int i = 0; i <= 6; ++i) {
    double a = (i - 6) * .2;
    p.update(i * dt, {moving(i * dt, {std::cos(a), std::sin(a)}),
                      moving(i * dt, {std::cos(a), -std::sin(a)}, 2)});
  }
  auto out = p.forecast(6 * dt);
  ASSERT_EQ(out.size(), 2u);
  for (size_t j = 0; j < 2; ++j) {
    const auto& s = out[j].samples[19];
    EXPECT_NEAR(s.center.x(), 2 + std::sin(1.), 1e-9);
    EXPECT_NEAR(s.center.y(), -1 + (j ? -1. : 1.) * (1 - std::cos(1.)), 1e-9);
  }
  p.update(7 * dt, {});
  p.update(8 * dt, {moving(8 * dt)});
  EXPECT_NEAR(p.forecast(8 * dt).front().samples.back().center.y(), -1., 1e-10);
}

TEST(Prediction, BrakingNeverReversesAndAccelerationIsBounded) {
  Predictor p;
  for (int i = 0; i <= 6; ++i)
    p.update(i * dt, {moving(i * dt, {1. - .1 * i, 0}), moving(i * dt, {.4 + .1 * i, 0}, 2)});
  auto out = p.forecast(6 * dt);
  ASSERT_EQ(out.size(), 2u);
  double prev = 2.;
  for (auto& s : out[0].samples) {
    EXPECT_GE(s.center.x() + 1e-10, prev);
    prev = s.center.x();
  }
  EXPECT_NEAR(prev, 2.16, 1e-9);
  EXPECT_NEAR(out[1].samples.back().center.x(), 2 + 2.8 + .5 * (2.8 - .5), 1e-9);
}

TEST(Prediction, AbruptHeadingChangeIsNotASustainedTurn) {
  Predictor p;
  for (int i = 0; i < 7; i++) {
    // Identical endpoint rates, but the intermediate measurements jump.
    double a = i < 3 ? 0. : (i == 3 ? .6 : 1.2);
    p.update(i * dt, {moving(i * dt, {std::cos(a), std::sin(a)})});
  }
  auto out = p.forecast(6 * dt);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_NEAR(out[0].samples.back().center.x(), 2 + 2.8 * std::cos(1.2), 1e-9);
  EXPECT_NEAR(out[0].samples.back().center.y(), -1 + 2.8 * std::sin(1.2), 1e-9);
}

TEST(Prediction, MeasurementGapResetsManeuverEvidence) {
  Predictor p;
  for (int i = 0; i <= 5; ++i) p.update(i * dt, {moving(i * dt, {1. - .1 * i, 0})});
  auto old = moving(5 * dt, {.5, 0});
  old.coasting = true;
  p.update(6 * dt, {old});
  p.update(7 * dt, {moving(7 * dt, {.5, 0})});
  EXPECT_NEAR(p.forecast(7 * dt)[0].samples.back().center.x(), 3.4, 1e-9);
}
TEST(Uncertainty, SameTrajectoryAndFootprintWithBothNoiseModels) {
  Config original;
  original.adaptive_noise = false;
  Predictor fixed(original), adaptive;
  bool different_cov = false;
  for (int i = 0; i < 15; ++i) {
    const Time t = i * dt;
    auto states = std::vector<State>{
        moving(t, {.35, .02}), moving(t, {std::cos(.2 * i), std::sin(.2 * i)}, 2),
        moving(t, {1. - .05 * i, 0}, 3), moving(t, {.4 + .05 * i, 0}, 4)};
    if (i == 12) {
      states.front().coasting = true;
      states.front().observed -= dt;
    }
    ASSERT_TRUE(fixed.update(t, states));
    ASSERT_TRUE(adaptive.update(t, states));
    for (Time lag : {Time(0), dt, 3 * dt, 4 * dt}) {
      auto a = fixed.forecast(t + lag), b = adaptive.forecast(t + lag);
      ASSERT_EQ(a.size(), b.size());
      for (size_t j = 0; j < a.size(); j++) {
        EXPECT_EQ(a[j].id, b[j].id);
        EXPECT_EQ(a[j].observed, b[j].observed);
        EXPECT_EQ(a[j].coasting, b[j].coasting);
        EXPECT_EQ(a[j].radius, b[j].radius);
        ASSERT_EQ(a[j].samples.size(), b[j].samples.size());
        for (size_t k = 0; k < a[j].samples.size(); k++) {
          const auto& x = a[j].samples[k];
          const auto& y = b[j].samples[k];
          EXPECT_EQ(x.stamp, y.stamp);
          EXPECT_EQ(x.center, y.center);
          EXPECT_TRUE(y.covariance.isApprox(y.covariance.transpose()));
          EXPECT_EQ(y.covariance.llt().info(), Eigen::Success);
          different_cov |= !x.covariance.isApprox(y.covariance);
        }
      }
    }
  }
  EXPECT_TRUE(different_cov);
}

TEST(Uncertainty, ConfidenceAgeAndCoasting) {
  // Extract the per-axis process term for a straight track.
  auto density = [](double variance, Time age, bool coast) {
    Predictor predictor;
    for (int i = 0; i <= 6; ++i) {
      auto s = moving(i * dt, {.30, 0});
      s.covariance.bottomRightCorner<2, 2>() *= variance / .01;
      predictor.update(i * dt, {s});
    }
    if (coast) {
      auto s = moving(6 * dt, {.30, 0});
      s.covariance.bottomRightCorner<2, 2>() *= variance / .01;
      s.coasting = true;
      predictor.update(7 * dt, {s});
    }
    auto out = predictor.forecast(6 * dt + age);
    double t = 2.8 + (age - (coast ? dt : 0)) * 1e-9;
    double var = out.at(0).samples.back().covariance(0, 0);
    return 3 * (var - .01 - t * t * variance) / (t * t * t);
  };
  const double fresh = density(.01, 0, false);
  EXPECT_GT(fresh, 0.);
  EXPECT_LT(fresh, .20);
  EXPECT_GT(density(.5, 0, false), fresh);
  EXPECT_GT(density(.01, dt, false), fresh);
  EXPECT_NEAR(density(.01, 700000000, false), .20, 1e-10);
  EXPECT_NEAR(density(.01, dt, true), .20, 1e-10);
}

TEST(Uncertainty, SurpriseCanExceedPriorAndGapRestoresPrior) {
  Config config;
  config.adaptive_noise = false;
  Predictor fixed(config), adaptive;
  auto step = [&](Time stamp, Vec v) {
    auto state = moving(stamp, v);
    adaptive.update(stamp, {state});
    fixed.update(stamp, {state});
    const auto a = adaptive.forecast(stamp);
    const auto b = fixed.forecast(stamp);
    return a.at(0).samples.back().covariance(1, 1) - b.at(0).samples.back().covariance(1, 1);
  };
  EXPECT_EQ(step(0, {1., 0}), 0.);
  EXPECT_GT(step(dt, {0., 1.}), 0.);
  EXPECT_EQ(step(3 * dt, {.3, 0}), 0.);
  EXPECT_LT(step(4 * dt, {.3, 0}), 0.);
  adaptive.reset();
  fixed.reset();
  EXPECT_EQ(step(0, {.3, 0}), 0.);
}

}  // namespace
}  // namespace prediction
