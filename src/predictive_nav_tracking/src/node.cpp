#include "node.hpp"
#include "predictive_nav_tracking/tracker.hpp"
#include <predictive_nav_msgs/msg/tracked_obstacle_array.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

namespace tracking {
using Laser = sensor_msgs::msg::LaserScan;
using Array = predictive_nav_msgs::msg::TrackedObstacleArray;
using Marker = visualization_msgs::msg::Marker;
using Markers = visualization_msgs::msg::MarkerArray;
using namespace std::chrono_literals;

namespace {
geometry_msgs::msg::Point point(double x, double y, double z = 0.) {
  geometry_msgs::msg::Point p;
  p.x = x;
  p.y = y;
  p.z = z;
  return p;
}

Markers visualize(const Array &out, const std::vector<Detection> &ds) {
  Markers result;
  auto add = [&](std::string ns, int type, int id, double x, double y, float r, float g,
                 float b) -> Marker & {
    auto &m = result.markers.emplace_back();
    m.header = out.header;
    m.ns = ns;
    m.id = id;
    m.type = type;
    m.pose.orientation.w = 1;
    m.pose.position = point(x, y, .05);
    m.color.r = r;
    m.color.g = g;
    m.color.b = b;
    m.color.a = .9;
    m.lifetime = rclcpp::Duration::from_seconds(.6);
    return m;
  };
  // This topic is private to the tracker. Clear expired IDs even on empty scans.
  add("clear", Marker::CUBE, 0, 0, 0, 0, 0, 0).action = Marker::DELETEALL;
  int i = 0;
  for (const auto &d : ds) {
    auto &m = add("detections", Marker::CYLINDER, i++, d.center.x(), d.center.y(), .65, .65, .65);
    m.scale.x = m.scale.y = 2 * d.radius;
    m.scale.z = .025;
    m.color.a = .35;
  }
  for (const auto &t : out.obstacles) {
    const double x = t.center.x, y = t.center.y;
    const int id = static_cast<int>(t.id & 0x7fffffffu);
    auto &body = add("tracks", Marker::CYLINDER, id, x, y, t.coasting ? 1.f : .1f, .8, .2);
    body.scale.x = body.scale.y = 2 * t.radius;
    body.scale.z = .10;
    body.color.a = .6;
    auto &label = add("ids", Marker::TEXT_VIEW_FACING, id, x, y, 1, 1, 1);
    label.pose.position.z = .42;
    label.scale.z = .19;
    label.text = std::to_string(t.id) + (t.coasting ? " (coast)" : "");
    auto &arrow = add("velocity", Marker::ARROW, id, x, y, .1, .65, 1);
    arrow.scale.x = .035;
    arrow.scale.y = .08;
    arrow.scale.z = .12;
    arrow.points = {point(0, 0, .10), point(t.velocity.x, t.velocity.y, .10)};
    auto &ring = add("position_95", Marker::LINE_STRIP, id, x, y, 1, .5, .1);
    ring.scale.x = .018;
    // Cholesky image of the 95% unit Gaussian contour in two dimensions.
    double a = std::sqrt(t.covariance[0]), b = t.covariance[4] / a;
    double c = std::sqrt(std::max(0., t.covariance[5] - b * b));
    for (int j = 0; j <= 48; ++j) {
      double u = std::sqrt(5.991) * std::cos(j * M_PI / 24),
             v = std::sqrt(5.991) * std::sin(j * M_PI / 24);
      ring.points.push_back(point(a * u, b * u + c * v, .12));
    }
  }
  return result;
}

class TrackingNode final : public rclcpp::Node {
  const std::string frame_ = declare_parameter<std::string>("tracking_frame", "odom");
  Config parameters() {
    Config cfg;
    cfg.range = declare_parameter("max_range", cfg.range);
    cfg.min_radius = declare_parameter("min_radius", cfg.min_radius);
    cfg.max_radius = declare_parameter("max_radius", cfg.max_radius);
    cfg.min_speed = declare_parameter("min_speed", cfg.min_speed);
    cfg.max_speed = declare_parameter("max_speed", cfg.max_speed);
    cfg.max_gap = declare_parameter("max_gap", cfg.max_gap);
    cfg.measurement_std = declare_parameter("measurement_std", cfg.measurement_std);
    cfg.acceleration_std = declare_parameter("acceleration_std", cfg.acceleration_std);
    return cfg;
  }
  Config cfg_ = parameters();
  Tracker tracker_{cfg_};
  tf2_ros::Buffer buffer_{get_clock()};
  tf2_ros::TransformListener listener_{buffer_, this, false};
  rclcpp::Publisher<Array>::SharedPtr output_ = create_publisher<Array>("tracked_obstacles", 1);
  rclcpp::Publisher<Markers>::SharedPtr markers_ = create_publisher<Markers>("tracking_markers", 1);
  rclcpp::Subscription<Laser>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr retry_;
  Laser::ConstSharedPtr pending_;
  std::chrono::steady_clock::time_point deadline_;
  int64_t last_stamp_ = 0, last_clock_ = 0;

  Pose sensor(const std::string &source, const rclcpp::Time &stamp) {
    auto tf = buffer_.lookupTransform(frame_, source, stamp).transform;
    const auto &q = tf.rotation;
    if (q.x * q.x + q.y * q.y > .0003)
      throw std::invalid_argument("Expected upright horizontal LiDAR");
    return {tf.translation.x, tf.translation.y, 2 * std::atan2(q.z, q.w)};
  }

  void process() {
    if (!pending_) return;
    const auto &s = *pending_;
    try {
      rclcpp::Time first(s.header.stamp);
      if (first.nanoseconds() <= 0 || s.header.frame_id.empty() || s.ranges.size() < 2 ||
          !std::isfinite(s.time_increment) || s.time_increment < 0 ||
          s.time_increment * (s.ranges.size() - 1) > 2.)
        throw std::invalid_argument("Invalid scan stamp, frame or duration");
      auto end =
          first + rclcpp::Duration::from_seconds(double(s.time_increment) * (s.ranges.size() - 1));
      if (end.nanoseconds() <= last_stamp_) {
        pending_.reset();
        return;
      }
      Pose start = sensor(s.header.frame_id, first);
      Pose finish = first == end ? start : sensor(s.header.frame_id, end);
      auto ds = detect({s.angle_min, s.angle_increment, s.range_min, s.range_max, s.ranges}, start,
                       finish, cfg_);
      auto tracks = tracker_.update(end.seconds(), ds);
      last_stamp_ = end.nanoseconds();
      Array msg;
      msg.header.stamp = end;
      msg.header.frame_id = frame_;
      for (const auto &tr : tracks) {
        auto &o = msg.obstacles.emplace_back();
        o.id = tr.id;
        o.center = point(tr.state.x(), tr.state.y());
        o.velocity.x = tr.state[2];
        o.velocity.y = tr.state[3];
        o.radius = tr.radius;
        for (int i = 0; i < 4; i++)
          for (int j = 0; j < 4; j++) o.covariance[i * 4 + j] = tr.covariance(i, j);
        o.coasting = tr.last_seen < end.seconds();
        o.last_observation = msg.header.stamp;
        if (o.coasting)
          o.last_observation = rclcpp::Time(static_cast<int64_t>(std::llround(tr.last_seen * 1e9)));
      }
      output_->publish(msg);
      if (markers_->get_subscription_count()) markers_->publish(visualize(msg, ds));
    } catch (const tf2::TransformException &e) {
      if (std::chrono::steady_clock::now() < deadline_) {
        if (retry_->is_canceled()) retry_->reset();
        return;
      }
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Dropping scan: %s", e.what());
    } catch (const std::invalid_argument &e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Dropping scan: %s", e.what());
    }
    pending_.reset();
  }

 public:
  explicit TrackingNode(const rclcpp::NodeOptions &options) : Node("obstacle_tracker", options) {
    if (frame_.empty()) throw std::invalid_argument("Empty tracking frame");
    sub_ = create_subscription<Laser>(
        "scan", rclcpp::SensorDataQoS().keep_last(1), [this](Laser::ConstSharedPtr scan) {
          if (scan->header.stamp.sec < 0 || scan->header.stamp.nanosec >= 1000000000u) return;
          auto time = now().nanoseconds();
          if (time < last_clock_) {
            tracker_.reset();
            last_stamp_ = 0;
            pending_.reset();
          }
          last_clock_ = time;
          if (pending_ && rclcpp::Time(scan->header.stamp) <= rclcpp::Time(pending_->header.stamp))
            return;
          pending_ = scan;
          deadline_ = std::chrono::steady_clock::now() + 120ms;
          process();
        });
    retry_ = create_wall_timer(5ms, [this] {
      process();
      if (!pending_) retry_->cancel();
    });
    retry_->cancel();
  }
};
}  // namespace
rclcpp::Node::SharedPtr make_node(const rclcpp::NodeOptions &options) {
  return std::make_shared<TrackingNode>(options);
}
}  // namespace tracking
