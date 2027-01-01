#include <nav2_costmap_2d/inflation_layer.hpp>
#include <nav2_mppi_controller/critic_function.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <tf2/utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include "encounter.hpp"

namespace mppi::critics {
using namespace predictive;
using Stats = std_msgs::msg::Float64MultiArray;
using Marker = visualization_msgs::msg::Marker;
using Clock = std::chrono::steady_clock;

class PredictiveRiskCritic final : public CriticFunction {
  Config cfg_;
  Stall stall_;
  Encounter encounter_;
  bool yield_ = false, timed_ = false;
  double reverse_limit_ = 0;
  bool clearance_guard_ = false;
  double forward_limit_;
  static constexpr float inscribed = nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
  float inflation_threshold_ = inscribed;

  // Discourage entering tight spaces before a downstream stop locks all motion.
  // When progress stalls, prefer endpoints with more clearance, retaining
  // the peak cost and all standard critics along the entire candidate path.
  void checkClearance(const models::Trajectories &tr, float *cost, size_t n, size_t steps,
                      double dt, bool stalled) const {
    if (inflation_threshold_ >= inscribed || (!clearance_guard_ && batch_.passes.empty())) return;
    // Outside a passing conflict only guard the next robot radius of travel.
    // Penalizing the full horizon here can pin MPPI before a bend.
    const size_t last =
        batch_.passes.empty()
            ? size_t(std::min(double(steps - 1), cfg_.radius / (forward_limit_ * dt)))
            : steps - 1;
    for (size_t i = 0; i < n; ++i) {
      float highest = inflation_threshold_;
      for (size_t k = last;;) {
        unsigned int mx, my;
        if (costmap_->worldToMap(tr.x(i, k), tr.y(i, k), mx, my))
          highest = std::max(highest, float(costmap_->getCost(mx, my)));
        if (k < 2) break;
        k -= 2;
      }
      float penalty = (highest - inflation_threshold_) / (inscribed - inflation_threshold_);
      if (stalled) {
        unsigned int mx, my;
        const float end = costmap_->worldToMap(tr.x(i, steps - 1), tr.y(i, steps - 1), mx, my)
                              ? costmap_->getCost(mx, my)
                              : inscribed;
        penalty += end / inscribed;
      }
      cost[i] += cfg_.weight * penalty;
    }
  }
  // Help a stationary optimizer rejoin a clear local path. Never propose
  // a command or override a stop. The normal scoring terms remain active.
  void rejoin(CriticData &data, size_t n, size_t steps) const {
    const auto &p = data.state.pose.pose.position;
    const auto &path = data.path;
    const float lookahead = 2 * cfg_.radius;
    unsigned int mx, my;
    for (size_t j = 0; j < path.x.size(); ++j) {
      const float x = path.x(j), y = path.y(j);
      if (std::hypot(x - p.x, y - p.y) < lookahead) continue;
      if (!costmap_->worldToMap(x, y, mx, my) || costmap_->getCost(mx, my) > inflation_threshold_)
        return;
      for (size_t i = 0; i < n; ++i) {
        const float dx = data.trajectories.x(i, steps - 1) - x;
        const float dy = data.trajectories.y(i, steps - 1) - y;
        const float miss = (dx * dx + dy * dy) / (lookahead * lookahead);
        data.costs(i) += cfg_.weight * miss / (1 + miss);
      }
      break;
    }
  }

  std::string mode_, frame_;
  Batch batch_;
  Grid grid_;
  rclcpp::Clock::SharedPtr clock_;
  struct Inbox {
    Forecast::ConstSharedPtr latest;
  };
  std::shared_ptr<Inbox> inbox_ = std::make_shared<Inbox>();
  rclcpp::SubscriptionBase::SharedPtr sub_;
  rclcpp_lifecycle::LifecyclePublisher<Stats>::SharedPtr stats_;
  rclcpp_lifecycle::LifecyclePublisher<Marker>::SharedPtr marker_;

  bool clearCell(Encounter::Point p) const {
    unsigned int mx, my;
    return costmap_->worldToMap(p.x, p.y, mx, my) &&
           costmap_->getCost(mx, my) <= inflation_threshold_;
  }
  void prepare(int64_t now, double dt) {
    auto msg = std::atomic_load(&inbox_->latest);
    if (!msg || msg->header.frame_id.empty() || msg->obstacles.empty()) return;
    auto t = ns(msg->header.stamp);
    if (t < 0 || now < t || now - t > 1e9 * cfg_.max_delay) return;
    Transform transform;
    if (msg->header.frame_id != frame_) {
      if (!t) return;
      try {
        auto tf = costmap_ros_->getTfBuffer()
                      ->lookupTransform(frame_, msg->header.frame_id,
                                        rclcpp::Time(t, clock_->get_clock_type()),
                                        rclcpp::Duration::from_seconds(0))
                      .transform;
        double yaw = tf2::getYaw(tf.rotation);
        transform = {tf.translation.x, tf.translation.y, std::cos(yaw), std::sin(yaw)};
      } catch (const tf2::TransformException &) {
        return;
      }
    }
    batch_.align(*msg, now, dt, cfg_, transform, mode_ == "gaussian");
  }
  void report(Clock::time_point start, int64_t now) {
    if (!stats_) return;
    Stats msg;
    msg.data = {std::chrono::duration<double, std::milli>(Clock::now() - start).count(),
                double(batch_.entries.size()), double(now) * 1e-9};
    stats_->publish(msg);
    if (!marker_->get_subscription_count()) return;
    Marker m;
    m.header.frame_id = frame_;
    m.header.stamp = rclcpp::Time(now);
    m.ns = "aligned_forecasts";
    m.type = Marker::SPHERE_LIST;
    m.pose.orientation.w = 1;
    m.scale.x = m.scale.y = m.scale.z = .06;
    m.lifetime = rclcpp::Duration::from_seconds(.2);
    for (const auto &e : batch_.entries) {
      geometry_msgs::msg::Point p;
      p.x = e.kernel.x;
      p.y = e.kernel.y;
      p.z = .12;
      std_msgs::msg::ColorRGBA c;
      c.a = 1;
      c.r = e.kernel.peak;
      c.g = 1 - c.r;
      m.points.push_back(p);
      m.colors.push_back(c);
    }
    if (m.points.empty()) m.action = Marker::DELETE;
    marker_->publish(m);
  }

 public:
  void initialize() override {
    auto node = parent_.lock();
    clock_ = node->get_clock();
    frame_ = costmap_ros_->getGlobalFrameID();
    auto get = parameters_handler_->getParamGetter(name_);
    constexpr auto fixed = ParameterType::Static;
    std::string topic;
    bool diagnostics;
    get(mode_, "mode", std::string("gaussian"), fixed);
    get(topic, "topic", std::string("predicted_obstacles"), fixed);
    get(clearance_guard_, "clearance_guard", false, fixed);
    get(yield_, "yield_in_corridors", false, fixed);
    parameters_handler_->getParamGetter(parent_name_)(reverse_limit_, "vx_min", 0., fixed);
    if (yield_ && (!std::isfinite(reverse_limit_) || reverse_limit_ >= 0 || !clearance_guard_ ||
                   mode_ != "gaussian"))
      throw std::invalid_argument(
          "Corridor yielding requires Gaussian mode, clearance_guard and vx_min < 0");
    get(timed_, "time_aware_passing", false, fixed);
    if (timed_) {
      auto limits = parameters_handler_->getParamGetter(parent_name_);
      auto &m = encounter_.motion;
      limits(m.accel, "ax_max", 3.f, fixed);
      limits(m.brake, "ax_min", -3.f, fixed);
      limits(m.omega, "wz_max", 1.9f, fixed);
      limits(m.alpha, "az_max", 3.5f, fixed);
      m.brake = -m.brake;
      if (!yield_ || !m.valid())
        throw std::invalid_argument(
            "Time-aware passing requires yielding and valid MPPI motion limits");
    }
    get(cfg_.margin, "clearance_margin", cfg_.margin, fixed);
    parameters_handler_->getParamGetter(parent_name_)(forward_limit_, "vx_max", .5, fixed);
    get(cfg_.weight, "cost_weight", cfg_.weight, fixed);
    get(cfg_.decay, "decay_time", cfg_.decay, fixed);
    get(cfg_.max_delay, "max_delay", cfg_.max_delay, fixed);
    get(cfg_.max_age, "max_observation_age", cfg_.max_age, fixed);
    get(cfg_.radius, "robot_radius",
        costmap_ros_->getUseRadius() ? costmap_ros_->getRobotRadius()
                                     : costmap_ros_->getLayeredCostmap()->getCircumscribedRadius(),
        fixed);
    get(diagnostics, "diagnostics", false, fixed);
    if (!(cfg_.margin >= 0 && std::isfinite(cfg_.margin) && std::isfinite(forward_limit_) &&
          forward_limit_ > 0 && cfg_.radius > 0 && cfg_.weight >= 0 && cfg_.decay > 0 &&
          cfg_.max_age > 0 && cfg_.max_delay > 0 &&
          std::isfinite(cfg_.radius + cfg_.weight + cfg_.decay + cfg_.max_age + cfg_.max_delay)))
      throw std::invalid_argument("Invalid predictive risk parameters");
    // One extra cell accounts for rasterization at the margin.
    auto inflation = nav2_costmap_2d::InflationLayer::getInflationLayer(costmap_ros_);
    if (mode_ == "gaussian" && inflation && inflation->isEnabled()) {
      double resolution = costmap_->getResolution();
      inflation_threshold_ = inflation->computeCost((cfg_.radius + cfg_.margin) / resolution + 1.);
    }
    if (mode_ != "grid" && mode_ != "gaussian")
      throw std::invalid_argument("Unknown predictive risk mode");
    sub_ =
        node->create_subscription<Forecast>(topic, 1, [box = inbox_](Forecast::ConstSharedPtr msg) {
          std::atomic_store(&box->latest, std::move(msg));
        });
    if (diagnostics) {
      stats_ = node->create_publisher<Stats>("predictive_risk/stats", 100);
      marker_ = node->create_publisher<Marker>("predictive_risk/markers", 1);
      stats_->on_activate();
      marker_->on_activate();
    }
  }
  void score(CriticData &data) override {
    if (!enabled_ || cfg_.weight == 0) return;
    auto start = Clock::now();
    auto now = clock_->now().nanoseconds();
    auto &tr = data.trajectories;
    size_t n = tr.x.shape()[0], steps = tr.x.shape()[1];
    if (!steps || !(data.model_dt > 0) || data.model_dt > 1) return;
    double dt = std::round(data.model_dt * 1e6) / 1e6;
    batch_.reset(steps, dt, cfg_);
    prepare(now, dt);
    auto free = [this](Encounter::Point p) { return clearCell(p); };
    if (batch_.entries.empty()) encounter_.active = false;
    if (!batch_.entries.empty() && batch_.norm > 0) {
      if (mode_ == "grid") {
        auto &p = data.state.pose.pose.position;
        grid_.build(batch_, p.x, p.y);
        grid_.score(batch_, tr.x.data(), tr.y.data(), data.costs.data(), n, cfg_.weight);
      } else {
        const auto &pose = data.state.pose.pose;
        float yaw = tf2::getYaw(pose.orientation);
        // Use the local plan direction so steering into a pass does not
        // change the classification of an oncoming track.
        if (data.path.x.size() > 1) {
          auto dx = data.path.x.back() - data.path.x.front();
          auto dy = data.path.y.back() - data.path.y.front();
          if (std::hypot(dx, dy) > .1f) yaw = std::atan2(dy, dx);
        }
        batch_.guide(pose.position.x, pose.position.y, std::cos(yaw), std::sin(yaw), forward_limit_,
                     dt);

        if (inflation_threshold_ < inscribed)
          batch_.openings(pose.position.x, pose.position.y, std::cos(yaw), std::sin(yaw),
                          forward_limit_ * dt * steps, costmap_->getResolution(),
                          [this](float x, float y) {
                            unsigned int mx, my;
                            return costmap_->worldToMap(x, y, mx, my) &&
                                   costmap_->getCost(mx, my) <= inflation_threshold_;
                          });

        if (yield_ && reverse_limit_ < 0 && inflation_threshold_ < inscribed) {
          Encounter::Point pos{float(pose.position.x), float(pose.position.y)};
          if (timed_) {
            auto &m = encounter_.motion;
            m.yaw = tf2::getYaw(pose.orientation);
            m.v = data.state.speed.linear.x;
            m.w = data.state.speed.angular.z;
          }
          if (encounter_.update(batch_, now, pos, {std::cos(yaw), std::sin(yaw)}, dt,
                                forward_limit_, -reverse_limit_, costmap_->getResolution(),
                                cfg_.radius + cfg_.margin, free)) {
            // Replace the passing preference only. Keep the forecast risk,
            // closest approach and inflation penalties.
            for (auto &pass : batch_.passes) pass.activation = pass.opening_weight = 0;
            encounter_.score(tr.x.data(), tr.y.data(), data.costs.data(), n, steps, pos,
                             cfg_.radius + cfg_.margin, cfg_.weight, free);
          }
        }
        batch_.score(tr.x.data(), tr.y.data(), data.costs.data(), n, cfg_.weight, tr.yaws.data());
      }
    }
    if (mode_ == "gaussian" && inflation_threshold_ < inscribed) {
      const auto &p = data.state.pose.pose.position;
      const bool constrained =
          clearance_guard_ && batch_.entries.empty() &&
          std::hypot(data.goal.position.x - p.x, data.goal.position.y - p.y) > cfg_.radius;
      bool stalled = stall_.update(now, p.x, p.y, costmap_->getResolution(),
                                   std::llround(steps * dt * 1e9), constrained);
      checkClearance(tr, data.costs.data(), n, steps, dt, stalled);
      if (stalled) rejoin(data, n, steps);
      if (yield_ && batch_.entries.empty())
        encounter_.resume(now, {float(p.x), float(p.y)}, stalled, free, tr.x.data(), tr.y.data(),
                          data.costs.data(), n, steps, cfg_.radius + cfg_.margin, cfg_.weight);
    }
    report(start, now);
  }
};
}  // namespace mppi::critics
PLUGINLIB_EXPORT_CLASS(mppi::critics::PredictiveRiskCritic, mppi::critics::CriticFunction)
