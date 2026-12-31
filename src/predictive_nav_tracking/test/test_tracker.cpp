#include "predictive_nav_tracking/tracker.hpp"
#include <gtest/gtest.h>
#include <Eigen/Cholesky>
#include <cmath>

using namespace tracking;
namespace {
Detection obs(double x, double y = 0.) { return {{x, y}, .25, .001225}; }

Scan render(Pose first, Pose last, const std::vector<Vec> &centers, double radius = .25) {
  Scan s{0, 2 * M_PI / 360, .03, 15, std::vector<float>(360, INFINITY)};
  for (size_t j = 0; j < 360; ++j) {
    double u = j / 359.,
           angle = j * s.step + first.yaw + u * std::remainder(last.yaw - first.yaw, 2 * M_PI);
    Vec beam(std::cos(angle), std::sin(angle));
    Vec origin(first.x + u * (last.x - first.x), first.y + u * (last.y - first.y));
    for (auto c : centers) {
      auto delta = c - origin;
      double d = delta.dot(beam);
      double term = radius * radius - delta.squaredNorm() + d * d;
      if (d > 0 && term > 0) s.ranges[j] = std::min(s.ranges[j], float(d - std::sqrt(term)));
    }
  }
  return s;
}

TEST(Detector, SeamAndBadRanges) {
  auto s = render({}, {}, {{3, 0}});
  s.ranges[45] = NAN;
  s.ranges[46] = 0;
  auto ds = detect(s, {}, {}, {});
  ASSERT_EQ(ds.size(), 1u);
  EXPECT_NEAR(ds.front().radius, .25, .001);
  EXPECT_NEAR(ds.front().center.x(), 3., .001);
  s.step = 0;
  EXPECT_THROW(detect(s, {}, {}, {}), std::invalid_argument);
}

TEST(Detector, WallAndCorner) {
  Scan s{-.4, .02, .1, 10, {}};
  for (int j = 0; j < 41; j++) s.ranges.push_back(1.0 / std::cos(s.angle + j * s.step));
  EXPECT_TRUE(detect(s, {}, {}, {}).empty());
  s.ranges.back() += .09;
  EXPECT_TRUE(detect(s, {}, {}, {}).empty());
}

TEST(Detector, DeskewStaticDuringTranslationAndRotation) {
  Tracker tracker;
  for (int i = 0; i < 10; i++) {
    Pose a{.10 * i, 0, 3.10 + .04 * i}, b{a.x + .08, 0, std::remainder(a.yaw + .08, 2 * M_PI)};
    auto ds = detect(render(a, b, {{2, 1}}), a, b, {});
    ASSERT_EQ(ds.size(), 1u);
    EXPECT_LT((ds[0].center - Vec(2, 1)).norm(), .001);
    EXPECT_TRUE(tracker.update(.2 * i, ds).empty());
  }
}

TEST(Tracker, TwoSimultaneousMoversFromLaserWithInterruption) {
  Tracker tracker;
  uint64_t id = 0;
  for (int i = 0; i < 18; i++) {
    Vec a(2, -1.2 + .12 * i), b(3.2, 1.3 - .1 * i);
    auto ds = detect(render({}, {}, {a, b}), {}, {}, {});
    auto ts = tracker.update(i * .2, ds);
    if (i == 3) {
      ASSERT_EQ(ts.size(), 2u);
      id = (ts[0].state.x() < ts[1].state.x() ? ts[0] : ts[1]).id;
    }
    if (i == 17) {
      ASSERT_EQ(ts.size(), 2u);
      for (const auto &tr : ts) {
        EXPECT_LT((tr.state.head<2>() - (tr.id == id ? a : b)).norm(), .04);
        EXPECT_NEAR(tr.state[3], tr.id == id ? .6 : -.5, .1);
      }
    }
  }
}

TEST(Tracker, TwoNoisyMovingDiscsRetainBothIdentities) {
  Tracker tracker;
  std::vector<uint64_t> ids;
  for (int i = 0; i < 20; ++i) {
    Vec a(2. + i * .07, 1.), b(3.2 - i * .05, -1.);
    auto s = render({}, {}, {a, b});
    for (size_t j = 0; j < s.ranges.size(); ++j) s.ranges[j] += .01 * std::sin(17 * j + i);
    auto ts = tracker.update(i * .2, detect(s, {}, {}, {}));
    if (i < 4) continue;
    ASSERT_EQ(ts.size(), 2u);
    if (ids.empty()) ids = {ts[0].id, ts[1].id};
    EXPECT_EQ(ts[0].id, ids[0]);
    EXPECT_EQ(ts[1].id, ids[1]);
    for (const auto &tr : ts) {
      auto target = tr.state.y() > 0 ? a : b;
      EXPECT_LT((tr.state.head<2>() - target).norm(), .05);
    }
  }
}

TEST(Tracker, CrossingWithAlternatingDetectionOrder) {
  Tracker tracker;
  for (int k = 0; k <= 20; k++) {
    std::vector<Detection> ds{obs(.1 * k, -.05), obs(2 - .1 * k, .05)};
    if (k % 2) std::reverse(ds.begin(), ds.end());
    auto ts = tracker.update(k * .2, ds);
    if (k < 2)
      EXPECT_TRUE(ts.empty());
    else {
      ASSERT_EQ(ts.size(), 2u);
      EXPECT_EQ(ts[0].id, 1u);
      EXPECT_NEAR(ts[0].state.x(), .1 * k, .03);
      EXPECT_NEAR(ts[1].state.x(), 2 - .1 * k, .03);
    }
  }
}

TEST(Tracker, UncertaintyMissRecoveryAndExpiration) {
  Tracker tracker;
  std::vector<Track> ts;
  for (int k = 0; k < 8; k++) ts = tracker.update(k * .2, {obs(.1 * k)});
  ASSERT_EQ(ts.size(), 1u);
  auto t = ts.front();
  auto coast = tracker.update(1.8, {});
  ASSERT_EQ(coast.size(), 1u);
  EXPECT_EQ(coast[0].last_seen, t.last_seen);
  EXPECT_GT(coast[0].covariance.trace(), t.covariance.trace());
  auto recovered = tracker.update(2., {obs(1.)});
  ASSERT_EQ(recovered.size(), 1u);
  EXPECT_EQ(recovered[0].id, t.id);
  EXPECT_LT(recovered[0].covariance.trace(), coast[0].covariance.trace());
  EXPECT_TRUE(recovered[0].covariance.llt().info() == Eigen::Success);
  EXPECT_TRUE(tracker.update(2.71, {}).empty());
  for (int i = 0; i < 4; i++) ts = tracker.update(3. + i * .2, {obs(1.5 + .1 * i)});
  ASSERT_EQ(ts.size(), 1u);
  EXPECT_NE(ts[0].id, t.id);
}

TEST(Tracker, StationaryThenMovingThenStopped) {
  Tracker tr;
  for (int i = 0; i < 20; i++) EXPECT_TRUE(tr.update(i * .2, {obs(.008 * std::sin(i))}).empty());
  std::vector<Track> ts;
  for (int i = 1; i <= 8; i++) ts = tr.update(3.8 + .2 * i, {obs(.1 * i)});
  ASSERT_EQ(ts.size(), 1u);
  for (int i = 1; i <= 8; i++) ts = tr.update(5.4 + .2 * i, {obs(.8)});
  EXPECT_TRUE(ts.empty());
}

TEST(Tracker, BadTimeAndConfiguration) {
  Tracker tr;
  tr.update(1., {});
  EXPECT_THROW(tr.update(1., {}), std::invalid_argument);
  EXPECT_THROW(tr.update(.5, {}), std::invalid_argument);
  EXPECT_THROW(tr.update(NAN, {}), std::invalid_argument);
  tr.reset();
  EXPECT_NO_THROW(tr.update(.5, {}));
  Config cfg;
  cfg.max_gap = -1;
  EXPECT_THROW(cfg.validate(), std::invalid_argument);
}

TEST(Tracker, FastConfirmationRequiresConsistentAdjacentEvidence) {
  Tracker tr;
  EXPECT_TRUE(tr.update(0, {obs(0)}).empty());
  auto fast = tr.update(.2, {obs(.18)});
  ASSERT_EQ(fast.size(), 1u);
  EXPECT_EQ(fast[0].hits, 2);
  EXPECT_NEAR(fast[0].state[2], .9, .06);
  EXPECT_TRUE(tr.update(.4, {}).empty());
  auto mature = tr.update(.6, {obs(.54)});
  ASSERT_EQ(mature.size(), 1u);
  EXPECT_EQ(fast[0].id, mature[0].id);

  for (int i = 0; i < 4; ++i) {
    Tracker uncertain;
    uncertain.update(0, {obs(0)});
    Detection d = obs(.18);
    if (i == 0) d.variance = .01;
    if (i == 1) d.radius += .08;
    if (i == 2) uncertain.update(.1, {});
    EXPECT_TRUE(uncertain.update(i == 3 ? .4 : .2, {d}).empty());
  }
}

TEST(Detector, FourRayArcCannotCreateTracks) {
  // Put the center halfway between beams so exactly four rays hit.
  double a = M_PI / 360;
  Vec center(7 * std::cos(a), 7 * std::sin(a));
  auto ds = detect(render({}, {}, {center}), {}, {}, {});
  ASSERT_EQ(ds.size(), 1u);
  EXPECT_TRUE(ds[0].maintenance_only);
  EXPECT_GE(ds[0].variance, 4 * std::pow(Config{}.measurement_std, 2));
  Tracker tr;
  for (int i = 0; i < 5; ++i) {
    ds[0].center.x() += .18;
    EXPECT_TRUE(tr.update(i * .2, ds).empty());
  }
  EXPECT_TRUE(tr.update(1., {obs(ds[0].center.x() + .18, ds[0].center.y())}).empty());
}

TEST(Tracker, SparseEvidencePreservesMatureIdentityAndSize) {
  Tracker tr;
  tr.update(0, {obs(0)});
  auto fast = tr.update(.2, {obs(.16)});
  ASSERT_EQ(fast.size(), 1u);
  auto sparse = [](double x) { return Detection{{x, 0.}, .32, .0049, true}; };
  EXPECT_TRUE(tr.update(.4, {sparse(.32)}).empty());
  ASSERT_EQ(tr.update(.6, {obs(.48)}).size(), 1u);
  for (int i = 4; i <= 6; ++i) {
    auto ts = tr.update(i * .2, {sparse(.16 * i)});
    ASSERT_EQ(ts.size(), 1u);
    EXPECT_EQ(ts[0].id, fast[0].id);
    EXPECT_DOUBLE_EQ(ts[0].last_seen, i * .2);
    EXPECT_DOUBLE_EQ(ts[0].radius, .25);
  }
  auto recovered = tr.update(1.4, {obs(1.12)});
  ASSERT_EQ(recovered.size(), 1u);
  EXPECT_EQ(recovered[0].id, fast[0].id);
  auto invalid = sparse(1.28);
  invalid.radius = .4;
  auto coast = tr.update(1.6, {invalid, sparse(2.4)});
  ASSERT_EQ(coast.size(), 1u);
  EXPECT_DOUBLE_EQ(coast[0].last_seen, 1.4);
}
}  // namespace
