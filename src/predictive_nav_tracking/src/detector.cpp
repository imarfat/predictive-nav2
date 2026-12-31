#include "predictive_nav_tracking/tracker.hpp"
#include <Eigen/Cholesky>
#include <cmath>
#include <stdexcept>

namespace tracking {
namespace {
using Cluster = std::vector<Vec>;

// Require a compact convex return. A wall fragment may have a short chord,
// but it lacks a consistent near-facing arc.
std::optional<Detection> fit(const Cluster &points, Vec origin, const Config &cfg) {
  if (points.size() < 4) return {};
  const Vec chord = points.back() - points.front();
  const double width = chord.norm();
  if (width < cfg.min_radius || width > 2.1 * cfg.max_radius) return {};
  const Vec mid = (points.front() + points.back()) / 2;
  Vec normal(-chord.y() / width, chord.x() / width);
  if (normal.dot(mid - origin) < 0) normal = -normal;
  double sag = 0;
  for (const Vec &p : points) sag += normal.dot(mid - p);
  if (sag / points.size() < std::max(0.012, width * 0.045)) return {};

  // At grazing incidence a single point on the far face of a shelf
  // can bend a straight segment into an apparent arc. Check both ends.
  for (size_t skip : {0u, 1u}) {
    const auto &a = points[skip];
    const Vec line = points[points.size() - 2 + skip] - a;
    if (line.norm() < 0.25 || line.norm() < 0.65 * width) continue;
    const Vec perpendicular = Vec(-line.y(), line.x()).normalized();
    double sum = 0;
    for (size_t j = skip; j < points.size() - 1 + skip; ++j)
      sum += std::pow(perpendicular.dot(points[j] - a), 2);
    if (sum < (points.size() - 1) * 0.018 * 0.018) return {};
  }

  // Geometric least squares on radial residuals, initialized on the
  // perpendicular bisector. Reject shallow or ill-conditioned arcs.
  Vec center = mid + normal * (0.25 * width);
  double radius = 0.55 * width;
  Eigen::Matrix3d h;
  for (int iter = 0; iter < 6; ++iter) {
    h.setZero();
    Eigen::Vector3d g = Eigen::Vector3d::Zero();
    for (const auto &p : points) {
      Vec d = center - p;
      const double r = d.norm();
      if (r < 1e-6) return {};
      Eigen::Vector3d j(d.x() / r, d.y() / r, -1.);
      h += j * j.transpose();
      g += j * (r - radius);
    }
    auto solver = h.ldlt();
    if (!solver.isPositive() || solver.rcond() < 1e-5) return {};
    Eigen::Vector3d delta = solver.solve(g);
    center -= delta.head<2>();
    radius -= delta.z();
    if (delta.norm() < 1e-5) break;
  }
  if (!center.allFinite() || !(radius >= cfg.min_radius && radius <= cfg.max_radius) ||
      width < 1.05 * radius || (center - mid).dot(normal) < -0.02)
    return {};
  double mse = 0;
  for (const auto &p : points) mse += std::pow((center - p).norm() - radius, 2);
  mse /= points.size();
  if (mse > std::pow(0.02 + 0.035 * radius, 2)) return {};
  double stddev = cfg.measurement_std * std::max(1., 1.6 * radius / width);
  // Four rays give only one residual degree of freedom. Such a fit
  // can support an existing mover, but cannot establish one.
  const bool sparse = points.size() == 4;
  return Detection{center, radius, (stddev * stddev + mse) * (sparse ? 4. : 1.), sparse};
}
}  // namespace

std::vector<Detection> detect(const Scan &s, Pose first, Pose last, const Config &cfg) {
  const size_t n = s.ranges.size();
  if (n < 2 || !std::isfinite(s.angle) || !std::isfinite(s.step) || s.step == 0 ||
      !(s.min_range >= 0 && s.max_range > s.min_range))
    throw std::invalid_argument("Invalid scan geometry");
  const auto step = std::abs(s.step);
  const double turn = std::remainder(last.yaw - first.yaw, 2 * M_PI);
  std::vector<Cluster> clusters;
  bool split = true;
  double previous = 0;
  auto threshold = [step](double r) { return 0.07 + 2.2 * step * r; };
  for (size_t i = 0; i < n; ++i) {
    double r = s.ranges[i];
    if (!std::isfinite(r) || r <= 0 || r < s.min_range || r > std::min(s.max_range, cfg.range)) {
      split = true;
      continue;
    }
    double u = double(i) / (n - 1);
    double a = s.angle + i * s.step + first.yaw + u * turn;
    Vec p(first.x + u * (last.x - first.x) + r * std::cos(a),
          first.y + u * (last.y - first.y) + r * std::sin(a));
    if (split || (p - clusters.back().back()).norm() > threshold(std::min(r, previous)))
      clusters.emplace_back();
    clusters.back().push_back(p);
    split = false;
    previous = r;
  }
  auto valid = [&](double r) {
    return std::isfinite(r) && r > 0 && r >= s.min_range && r <= std::min(s.max_range, cfg.range);
  };
  if (clusters.size() > 1 && valid(s.ranges.front()) && valid(s.ranges.back()) &&
      std::abs(step * (n - 1) - 2 * M_PI) <= 1.5 * step &&
      (clusters.front().front() - clusters.back().back()).norm() <
          threshold(std::min<double>(s.ranges.front(), s.ranges.back()))) {
    auto &tail = clusters.back();
    tail.insert(tail.end(), clusters.front().begin(), clusters.front().end());
    clusters.erase(clusters.begin());
  }
  std::vector<Detection> result;
  for (const auto &cluster : clusters)
    if (auto d = fit(cluster, {first.x, first.y}, cfg)) result.push_back(*d);
  return result;
}
}  // namespace tracking
