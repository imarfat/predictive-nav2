#include "node.hpp"
#include "predictive_nav_prediction/predictor.hpp"
#include <predictive_nav_msgs/msg/obstacle_prediction_array.hpp>
#include <predictive_nav_msgs/msg/tracked_obstacle_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <cmath>

namespace prediction {
namespace {
using Tracks = predictive_nav_msgs::msg::TrackedObstacleArray;
using Array = predictive_nav_msgs::msg::ObstaclePredictionArray;
using Marker = visualization_msgs::msg::Marker;
using Markers = visualization_msgs::msg::MarkerArray;

bool validStamp(const builtin_interfaces::msg::Time& t) {
  return t.sec >= 0 && t.nanosec < 1000000000;
}
geometry_msgs::msg::Point point(double x, double y, double z = 0.) {
  geometry_msgs::msg::Point p;
  p.x = x;
  p.y = y;
  p.z = z;
  return p;
}
Markers visualize(const Array& out) {
  Markers result;
  auto add = [&](const std::string& ns, int type, float r, float g, float b,
                 float alpha) -> Marker& {
    auto& m = result.markers.emplace_back();
    m.ns = ns;
    m.header = out.header;
    m.id = static_cast<int>(result.markers.size());
    m.type = type;
    m.pose.orientation.w = 1;
    m.color.r = r;
    m.color.g = g;
    m.color.b = b;
    m.color.a = alpha;
    m.lifetime = rclcpp::Duration::from_seconds(.3);
    return m;
  };
  add("clear", Marker::CUBE, 0, 0, 0, 0).action = Marker::DELETEALL;
  for (const auto& tr : out.obstacles) {
    auto& path = add("trajectories", Marker::LINE_STRIP, .2, .9, 1, 1);
    path.scale.x = .035;
    for (const auto& s : tr.samples) path.points.push_back(point(s.center.x, s.center.y, .18));
    const auto& end = tr.samples.back();
    auto& tag = add("forecast_ids", Marker::TEXT_VIEW_FACING, .85, .95, 1, 1);
    tag.text = std::to_string(tr.id);
    tag.scale.z = .16;
    tag.pose.position = point(end.center.x, end.center.y, .35);
    for (size_t i = 0; i < tr.samples.size(); ++i) {
      if ((i + 1) % 10 && i + 1 != tr.samples.size()) continue;
      const auto& s = tr.samples[i];
      auto& body = add("footprints", Marker::CYLINDER, .2, .9, 1, .22);
      body.pose.position = point(s.center.x, s.center.y, .08);
      body.scale.x = body.scale.y = 2 * tr.radius;
      body.scale.z = .03;
      auto& ring = add("prediction_95", Marker::LINE_STRIP, .78, .48, 1, .62);
      ring.pose.position = point(s.center.x, s.center.y, .1);
      ring.scale.x = .015;
      const double a = std::sqrt(std::max(0., s.covariance[0]));
      const double b = a > 0 ? s.covariance[2] / a : 0;
      const double c = std::sqrt(std::max(0., s.covariance[3] - b * b));
      for (int k = 0; k <= 40; ++k) {
        const double x = std::sqrt(5.99146) * std::cos(k * M_PI / 20);
        const double y = std::sqrt(5.99146) * std::sin(k * M_PI / 20);
        ring.points.push_back(point(a * x, b * x + c * y));
      }
    }
  }
  return result;
}

class PredictionNode final : public rclcpp::Node {
  Config parameters() {
    Config cfg;
    double step = declare_parameter("model_dt", .05);
    double age = declare_parameter("max_observation_age", .70);
    if (!(step > 0 && step <= 1 && age > 0 && age <= 60))
      throw std::invalid_argument("Invalid time limits");
    cfg.step = std::llround(step * 1e9);
    cfg.max_age = std::llround(age * 1e9);
    cfg.steps = declare_parameter("time_steps", 56);
    cfg.spectral_density = declare_parameter("acceleration_spectral_density", cfg.spectral_density);
    cfg.adaptive_noise = declare_parameter("adaptive_noise", cfg.adaptive_noise);
    return cfg;
  }
  Config cfg_ = parameters();
  Predictor predictor_{cfg_};
  std::string frame_;
  Time last_clock_ = -1, source_ = -1;
  rclcpp::Publisher<Array>::SharedPtr output_ = create_publisher<Array>("predicted_obstacles", 1);
  rclcpp::Publisher<Markers>::SharedPtr markers_ =
      create_publisher<Markers>("prediction_markers", 1);
  rclcpp::Subscription<Tracks>::SharedPtr tracks_;
  rclcpp::TimerBase::SharedPtr timer_;

  void clear() {
    predictor_.reset();
    frame_.clear();
    source_ = -1;
  }
  Time clockTime() {
    const Time current = now().nanoseconds();
    if (current < last_clock_) clear();
    last_clock_ = current;
    return current;
  }
  void receive(const Tracks& tracks) {
    const auto current = clockTime();
    if (tracks.header.frame_id.empty() || !validStamp(tracks.header.stamp)) return;
    const auto stamp = rclcpp::Time(tracks.header.stamp).nanoseconds();
    if (stamp <= source_ || stamp > current + cfg_.step || current - stamp > cfg_.max_age) return;
    if (frame_ != tracks.header.frame_id) clear();
    std::vector<State> states;
    for (const auto& tr : tracks.obstacles) {
      if (!validStamp(tr.last_observation)) continue;
      Eigen::Map<const Eigen::Matrix<double, 4, 4, Eigen::RowMajor>> p(tr.covariance.data());
      states.push_back({tr.id,
                        {tr.center.x, tr.center.y},
                        {tr.velocity.x, tr.velocity.y},
                        p,
                        tr.radius,
                        rclcpp::Time(tr.last_observation).nanoseconds(),
                        tr.coasting});
    }
    predictor_.update(stamp, states);
    frame_ = tracks.header.frame_id;
    source_ = stamp;
  }
  void publish() {
    const auto origin = clockTime();
    if (source_ < 0 || origin < source_) return;
    Array out;
    out.header.frame_id = frame_;
    out.header.stamp = rclcpp::Time(origin);
    out.source_stamp = rclcpp::Time(source_);
    out.step = rclcpp::Duration::from_nanoseconds(cfg_.step);
    for (const auto& path : predictor_.forecast(origin)) {
      auto& tr = out.obstacles.emplace_back();
      tr.id = path.id;
      tr.radius = path.radius;
      tr.coasting = path.coasting;
      tr.last_observation = rclcpp::Time(path.observed);
      tr.samples.reserve(path.samples.size());
      for (const auto& s : path.samples) {
        auto& dst = tr.samples.emplace_back();
        dst.stamp = rclcpp::Time(s.stamp);
        dst.center = point(s.center.x(), s.center.y());
        dst.covariance = {s.covariance(0, 0), s.covariance(0, 1), s.covariance(1, 0),
                          s.covariance(1, 1)};
      }
    }
    output_->publish(out);
    if (markers_->get_subscription_count()) markers_->publish(visualize(out));
    if (origin - source_ > cfg_.max_age) clear();
  }

 public:
  explicit PredictionNode(const rclcpp::NodeOptions& options)
      : Node("obstacle_predictor", options) {
    tracks_ = create_subscription<Tracks>("tracked_obstacles", 1,
                                          [this](const Tracks& s) { receive(s); });
    timer_ = create_timer(std::chrono::nanoseconds(cfg_.step), [this] { publish(); });
  }
};
}  // namespace
rclcpp::Node::SharedPtr make_node(const rclcpp::NodeOptions& options) {
  return std::make_shared<PredictionNode>(options);
}
}  // namespace prediction
