#include "uav_nav_core/dynamic_obstacles.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace uav_nav_core
{

std::vector<DynamicObstacle> fromMsg(const uav_nav_msgs::msg::DynamicObstacleArray & msg)
{
  std::vector<DynamicObstacle> out;
  out.reserve(msg.obstacles.size());
  for (const auto & o : msg.obstacles) {
    DynamicObstacle d;
    d.id = o.id;
    d.position = {o.position.x, o.position.y, o.position.z};
    d.velocity = {o.velocity.x, o.velocity.y, o.velocity.z};
    d.size = {o.size.x, o.size.y, o.size.z};
    d.floating = o.floating;
    if (d.position.allFinite() && d.velocity.allFinite() && d.size.allFinite()) {out.push_back(d);}
  }
  return out;
}

std::vector<Eigen::AlignedBox3d> sweptBoxes(
  const std::vector<DynamicObstacle> & obstacles, double from, double horizon, double margin,
  double ground_z)
{
  std::vector<Eigen::AlignedBox3d> out;
  out.reserve(obstacles.size());
  for (const auto & o : obstacles) {
    const Eigen::Vector3d half = 0.5 * o.size.cwiseAbs() + Eigen::Vector3d::Constant(std::max(margin, 0.0));
    const Eigen::Vector3d a = o.position + o.velocity * from;
    const Eigen::Vector3d b = o.position + o.velocity * (from + std::max(horizon, 0.0));
    Eigen::AlignedBox3d box(a - half, a + half);
    box.extend(Eigen::AlignedBox3d(b - half, b + half));
    if (!o.floating && std::isfinite(ground_z) && box.min().z() > ground_z) {box.min().z() = ground_z;}
    out.push_back(box);
  }
  return out;
}

std::pair<double, double> Arrival::window(double d) const
{
  d = std::max(d, 0.0);
  const double earliest = fast_speed > 0.0 ? d / fast_speed : 0.0;
  const double latest = slow_speed > 0.0 ? d / slow_speed : std::numeric_limits<double>::infinity();
  return {std::max(0.0, earliest - slack), std::max(earliest, latest) + slack};
}

std::vector<Eigen::AlignedBox3d> MovingObjects::boxesAt(double d) const
{
  if (objects.empty()) {return {};}
  const auto [from, to] = arrival.window(d);
  const double end = std::min(to, horizon);
  if (from > end) {return {};}
  return sweptBoxes(objects, age + from, end - from, margin, ground_z);
}

size_t MovingObjects::dropCovering(const Eigen::Vector3d & p, const Eigen::Vector3d & box_size)
{
  const Eigen::AlignedBox3d vehicle(p - 0.5 * box_size, p + 0.5 * box_size);
  const size_t before = objects.size();
  MovingObjects one = *this;
  std::vector<DynamicObstacle> kept;
  kept.reserve(objects.size());
  for (const auto & o : objects) {
    one.objects = {o};
    bool covers = false;
    for (const auto & b : one.boxesAt(0.0)) {
      // Overlapping, not only touching.
      covers = covers || ((b.min().array() < vehicle.max().array()).all() &&
        (vehicle.min().array() < b.max().array()).all());
    }
    if (!covers) {kept.push_back(o);}
  }
  objects = std::move(kept);
  return before - objects.size();
}

DynamicObstacleSubscription::DynamicObstacleSubscription(
  rclcpp_lifecycle::LifecycleNode & node, const std::string & topic)
: topic_(topic)
{
  if (topic.empty()) {return;}
  sub_ = node.create_subscription<uav_nav_msgs::msg::DynamicObstacleArray>(
    topic, rclcpp::QoS(5),
    [this](const uav_nav_msgs::msg::DynamicObstacleArray & m) {
      auto obstacles = fromMsg(m);
      std::lock_guard<std::mutex> lk(mutex_);
      obstacles_ = std::move(obstacles);
      stamp_ = rclcpp::Time(m.header.stamp, RCL_ROS_TIME);
      have_ = true;
      ++received_;
    });
}

std::vector<DynamicObstacle> DynamicObstacleSubscription::latest(
  const rclcpp::Time & now, double timeout, double * age) const
{
  std::lock_guard<std::mutex> lk(mutex_);
  if (!have_) {return {};}
  const double a = std::max(0.0, (now - stamp_).seconds());
  if (age) {*age = a;}
  if (a > timeout) {return {};}
  return obstacles_;
}

std::vector<Eigen::AlignedBox3d> DynamicObstacleSubscription::boxes(
  const rclcpp::Time & now, double timeout, double horizon, double margin) const
{
  double age = 0.0;
  const auto obstacles = latest(now, timeout, &age);
  return sweptBoxes(obstacles, age, horizon, margin, ground_z_);
}

MovingObjects DynamicObstacleSubscription::moving(
  const rclcpp::Time & now, double timeout, double horizon, double margin,
  const Arrival & arrival, const Eigen::Vector3d & origin) const
{
  MovingObjects m;
  m.objects = latest(now, timeout, &m.age);
  m.arrival = arrival;
  m.horizon = horizon;
  m.margin = margin;
  m.ground_z = ground_z_;
  m.origin = origin;
  return m;
}

size_t DynamicObstacleSubscription::received() const
{
  std::lock_guard<std::mutex> lk(mutex_);
  return received_;
}

}  // namespace uav_nav_core
