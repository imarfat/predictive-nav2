#include "predictive_nav_prediction/predictor.hpp"
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>

namespace prediction {
namespace {
bool valid(const State& s, Time stamp) {
  if (s.observed < 0 || s.observed > stamp || !s.position.allFinite() || !s.velocity.allFinite() ||
      !std::isfinite(s.radius) || s.radius <= 0 || !s.covariance.allFinite() ||
      !s.covariance.isApprox(s.covariance.transpose(), 1e-8))
    return false;
  Eigen::LDLT<Eigen::Matrix4d> decomposition(s.covariance);
  return decomposition.info() == Eigen::Success && decomposition.isPositive();
}
double angle(const Vec& a, const Vec& b) {
  return std::atan2(a.x() * b.y() - a.y() * b.x(), a.dot(b));
}
}  // namespace

Predictor::Predictor(Config config) : cfg_(config) {
  if (cfg_.step <= 0 || cfg_.step > 1000000000 || cfg_.steps < 1 || cfg_.steps > 1000 ||
      cfg_.max_age <= 0 || !std::isfinite(cfg_.spectral_density) || cfg_.spectral_density < 0)
    throw std::invalid_argument("Invalid forecast configuration");
}

void Predictor::reset() {
  tracks_.clear();
  source_ = -1;
}

bool Predictor::update(Time stamp, const std::vector<State>& states) {
  if (stamp <= source_) return false;
  std::set<uint64_t> ids;
  for (const State& s : states) {
    if (!valid(s, stamp) || stamp - s.observed > cfg_.max_age || !ids.insert(s.id).second) continue;
    auto& h = tracks_[s.id];
    h.state = s;
    if (s.coasting || s.observed != stamp) continue;
    auto& m = h.measured;
    if (!m.empty() && stamp - m.back().first > 300000000) m.clear();
    m.emplace_back(stamp, s.velocity);
    while (stamp - m.front().first > 1300000000) m.pop_front();
    h.estimate();
  }
  for (auto it = tracks_.begin(); it != tracks_.end();) {
    if (!ids.count(it->first))
      it = tracks_.erase(it);
    else
      ++it;
  }
  source_ = stamp;
  return true;
}

void Predictor::History::estimate() {
  turn = acceleration = 0;
  // Two successive time intervals must agree on the maneuver sign.
  if (measured.size() < 3 || state.velocity.norm() < .18) return;
  const auto& a = measured.front();
  const auto& c = measured.back();
  const Time middle = a.first + (c.first - a.first) / 2;
  const auto& b =
      *std::min_element(measured.begin(), measured.end(), [middle](const auto& x, const auto& y) {
        return std::abs(x.first - middle) < std::abs(y.first - middle);
      });
  const double left = (b.first - a.first) * 1e-9, right = (c.first - b.first) * 1e-9;
  if (std::min(left, right) < .35) return;
  const Vec& u = a.second;
  const Vec& v = b.second;
  const Vec& w = c.second;
  double first = angle(u, v) / left, last = angle(v, w) / right;
  double rate = (first * left + last * right) / (left + right);
  if (std::min({u.norm(), v.norm(), w.norm()}) > .35 && first * last > 0 &&
      std::abs(first - last) < .9 && std::abs(rate) > .35 && std::abs(rate) < 1.6) {
    // A single abrupt corner can mimic a slow arc at the three endpoints.
    // Reject it if the intermediate headings do not follow the same arc.
    for (const auto& [stamp, velocity] : measured) {
      if (std::abs(angle(u, velocity) - rate * (stamp - a.first) * 1e-9) > .25) return;
    }
    turn = rate;
    return;
  }
  const double accel = (w.norm() - u.norm()) / (left + right);
  if (std::abs(first) < .45 && std::abs(last) < .45 &&
      (v.norm() - u.norm()) * (w.norm() - v.norm()) > 0 && std::abs(w.norm() - u.norm()) > .20 &&
      std::abs(accel) > .15 && std::abs(accel) < .8)
    acceleration = accel;
}

double Predictor::History::density(Time origin, const Config& cfg) const {
  const double prior = cfg.spectral_density;
  if (!cfg.adaptive_noise || measured.size() < 2 || prior == 0) return prior;

  // Per-axis velocity residual energy over the existing measurement window.
  // For a fitted maneuver use intermediate samples: the endpoints determined
  // the rate and would understate the error if used to check the fit.
  const auto& [start, v] = measured.front();
  const double span = (measured.back().first - start) * 1e-9;
  double evidence = 0;
  if (turn == 0 && acceleration == 0) {
    evidence = (measured.back().second - v).squaredNorm() / (2 * span);
    // Straight history cannot rule out a sudden right-angle turn. Protect
    // the part of the prior needed for a same-speed turn over this horizon.
    const double horizon = cfg.step * cfg.steps * 1e-9;
    const double turn_risk = 6 * state.velocity.squaredNorm() / (5.99146 * horizon);
    evidence = std::max(evidence, std::min(prior, turn_risk));
  } else {
    for (size_t i = 1; i + 1 < measured.size(); ++i) {
      const auto& [stamp, velocity] = measured[i];
      const double dt = (stamp - start) * 1e-9;
      Vec expected;
      if (turn != 0) {
        expected = std::cos(turn * dt) * v + std::sin(turn * dt) * Vec(-v.y(), v.x());
      } else {
        expected = v + acceleration * dt * v.normalized();
      }
      evidence += (velocity - expected).squaredNorm() / (2 * dt);
    }
    evidence /= measured.size() - 2;
  }
  // Favor the prior for uncertain velocities or short histories. Only fresh
  // evidence may reduce noise. Large unexplained changes can exceed the prior.
  const double variance = state.covariance.bottomRightCorner<2, 2>().trace() / 2;
  double weight = prior * span / (prior * span + variance);
  if (evidence < prior) {
    if (state.coasting) return prior;
    weight *= 1. - double(origin - state.observed) / cfg.max_age;
  }
  return prior + weight * (evidence - prior);
}

Vec Predictor::History::displacement(double t) const {
  const Vec& v = state.velocity;
  const double speed = v.norm();
  if (speed < .05) return Vec::Zero();
  if (turn != 0) {
    const double a = turn * t;
    return (std::sin(a) * v + (1 - std::cos(a)) * Vec(-v.y(), v.x())) / turn;
  }
  if (acceleration == 0) return t * v;
  // Continue braking only to rest. Limit positive acceleration to one second.
  double active = std::min(t, acceleration < 0 ? -speed / acceleration : 1.);
  return v * (t + acceleration * active * (t - .5 * active) / speed);
}

std::vector<Forecast> Predictor::forecast(Time origin) const {
  std::vector<Forecast> output;
  if (source_ < 0 || origin < source_ || origin - source_ > cfg_.max_age ||
      origin > std::numeric_limits<Time>::max() - cfg_.step * cfg_.steps)
    return output;
  output.reserve(tracks_.size());
  for (const auto& [id, h] : tracks_) {
    const auto& s = h.state;
    if (origin - s.observed > cfg_.max_age) continue;
    const double q = h.density(origin, cfg_);
    Forecast result{id, s.radius, s.observed, s.coasting, {}};
    result.samples.reserve(cfg_.steps);
    for (int k = 1; k <= cfg_.steps; k++) {
      const auto target = origin + k * cfg_.step;
      // Coasting states already include propagation through the source stamp.
      const double t = (target - source_) * 1e-9;
      Vec delta = h.displacement(t);
      const auto& p = s.covariance;
      Eigen::Matrix2d cov = p.topLeftCorner<2, 2>() +
                            t * (p.topRightCorner<2, 2>() + p.bottomLeftCorner<2, 2>()) +
                            t * t * p.bottomRightCorner<2, 2>();
      cov.diagonal().array() += q * t * t * t / 3.;
      // Retain CV dispersion and allow for disagreement about sustained motion.
      Vec change = delta - t * s.velocity;
      cov += .25 * change * change.transpose();
      result.samples.push_back({target, s.position + delta, cov});
    }
    output.push_back(std::move(result));
  }
  return output;
}
}  // namespace prediction
