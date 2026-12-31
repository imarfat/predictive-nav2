#include "predictive_nav_tracking/tracker.hpp"
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace tracking {
void Config::validate() const {
  for (auto v : {range, min_radius, max_radius, measurement_std, acceleration_std, min_speed,
                 max_speed, max_gap})
    if (!std::isfinite(v) || v <= 0)
      throw std::invalid_argument("Expected finite positive parameters");
  if (min_radius >= max_radius || min_speed >= max_speed)
    throw std::invalid_argument("Reversed tracker limits");
}
Tracker::Tracker(Config config) : cfg_(config) { cfg_.validate(); }
void Tracker::reset() {
  stamp_.reset();
  tracks_.clear();
}

namespace {
constexpr double miss = 12.;
using Cost = std::vector<std::vector<double>>;

// Rectangular Hungarian assignment. Each row has an additional dummy
// column available so no track is forced onto an implausible observation.
std::vector<size_t> assign(const Cost &cost) {
  const size_t n = cost.size(), m = cost.front().size();
  std::vector<double> u(n + 1), v(m + 1);
  std::vector<size_t> owner(m + 1), parent(m + 1), result(n);
  for (size_t i = 1; i <= n; ++i) {
    owner[0] = i;
    size_t j = 0;
    std::vector<double> slack(m + 1, 1e9);
    std::vector<bool> used(m + 1);
    do {
      used[j] = true;
      size_t row = owner[j], next = 0;
      double delta = 1e9;
      for (size_t k = 1; k <= m; ++k) {
        if (used[k]) continue;
        const double a = cost[row - 1][k - 1] - u[row] - v[k];
        if (a < slack[k]) {
          slack[k] = a;
          parent[k] = j;
        }
        if (slack[k] < delta) {
          delta = slack[k];
          next = k;
        }
      }
      for (size_t k = 0; k <= m; ++k) {
        if (used[k]) {
          u[owner[k]] += delta;
          v[k] -= delta;
        } else
          slack[k] -= delta;
      }
      j = next;
    } while (owner[j]);
    do {
      owner[j] = owner[parent[j]];
      j = parent[j];
    } while (j);
  }
  for (size_t j = 1; j <= m; ++j)
    if (owner[j]) result[owner[j] - 1] = j - 1;
  return result;
}

Eigen::Matrix2d innovation(const Track &t, const Detection &d) {
  return t.covariance.topLeftCorner<2, 2>() + d.variance * Eigen::Matrix2d::Identity();
}
}  // namespace

std::vector<Track> Tracker::update(double stamp, const std::vector<Detection> &ds) {
  if (!std::isfinite(stamp) || (stamp_ && stamp <= *stamp_))
    throw std::invalid_argument("Non-increasing scan timestamp");
  for (const auto &d : ds)
    if (!d.center.allFinite() || !std::isfinite(d.radius) || d.radius <= 0 ||
        !std::isfinite(d.variance) || d.variance <= 0)
      throw std::invalid_argument("Invalid detection");
  const double previous = stamp_.value_or(stamp);
  const double dt = stamp - previous;
  stamp_ = stamp;
  tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(),
                               [&](const Track &t) { return stamp - t.last_seen > cfg_.max_gap; }),
                tracks_.end());

  Eigen::Matrix4d F = Eigen::Matrix4d::Identity();
  F(0, 2) = F(1, 3) = dt;
  Eigen::Matrix<double, 4, 2> G = Eigen::Matrix<double, 4, 2>::Zero();
  G(0, 0) = G(1, 1) = dt * dt / 2;
  G(2, 0) = G(3, 1) = dt;
  const Eigen::Matrix4d Q = G * G.transpose() * std::pow(cfg_.acceleration_std, 2);
  Cost costs(tracks_.size(), std::vector<double>(ds.size() + tracks_.size(), miss));
  for (size_t i = 0; i < tracks_.size(); ++i) {
    Track &t = tracks_[i];
    t.state = F * t.state;
    t.covariance = F * t.covariance * F.transpose() + Q;
    for (size_t j = 0; j < ds.size(); ++j) {
      const auto &d = ds[j];
      Vec e = d.center - t.state.head<2>();
      const double nis = e.dot(innovation(t, d).ldlt().solve(e));
      if (d.maintenance_only &&
          (!t.moving || t.hits < 3 || nis > 5.991 || std::abs(t.radius - d.radius) > 0.10)) {
        costs[i][j] = miss + 1;
        continue;
      }
      double score = nis + std::pow((t.radius - d.radius) / 0.10, 2);
      // Do not reward an imprecise arc just because its inflated variance reduces NIS.
      if (d.maintenance_only) score += 2 * std::log(4.);
      costs[i][j] = nis <= 9.21 && score < miss ? score : miss + 1;
    }
  }
  std::vector<bool> taken(ds.size());
  if (!tracks_.empty() && !ds.empty()) {
    auto pairs = assign(costs);
    for (size_t i = 0; i < tracks_.size(); ++i) {
      auto j = pairs[i];
      if (j >= ds.size()) continue;
      taken[j] = true;
      Track &t = tracks_[i];
      const auto &d = ds[j];
      // For adjacent, consistent first observations, reject zero motion
      // against their combined position variance (2-D, nominal 95%).
      const bool strong_pair =
          t.hits == 1 && t.last_seen == previous && dt <= 0.25 &&
          std::abs(t.radius - d.radius) < cfg_.measurement_std &&
          (d.center - t.anchor).squaredNorm() > 5.991 * (t.initial_variance + d.variance);
      const auto K = innovation(t, d).ldlt().solve(t.covariance.topRows<2>()).transpose().eval();
      t.state += K * (d.center - t.state.head<2>()).eval();
      Eigen::Matrix4d A = Eigen::Matrix4d::Identity();
      A.leftCols<2>() -= K;
      t.covariance = A * t.covariance * A.transpose() + d.variance * K * K.transpose();
      if (!d.maintenance_only) t.radius += 0.3 * (d.radius - t.radius);
      t.last_seen = stamp;
      ++t.hits;
      double speed = t.state.tail<2>().norm();
      if (speed < cfg_.min_speed * 0.6 || speed > cfg_.max_speed) {
        t.moving = false;
        t.anchor = t.state.head<2>();
      } else if ((strong_pair || t.hits >= 3) && speed >= cfg_.min_speed &&
                 (t.state.head<2>() - t.anchor).norm() >= 3 * cfg_.measurement_std) {
        t.moving = true;
      }
    }
  }
  for (size_t j = 0; j < ds.size(); ++j) {
    if (taken[j] || ds[j].maintenance_only) continue;
    const auto &d = ds[j];
    Eigen::Matrix4d P = Eigen::Matrix4d::Zero();
    P.diagonal() << d.variance, d.variance, 1., 1.;
    tracks_.push_back(
        {next_id_++, {d.center.x(), d.center.y(), 0, 0}, P, d.radius, stamp, d.center, d.variance});
  }
  std::vector<Track> output;
  for (const auto &t : tracks_)
    if (t.moving && (t.hits >= 3 || t.last_seen == stamp)) output.push_back(t);
  return output;
}
}  // namespace tracking
