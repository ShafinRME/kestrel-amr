// Copyright 2026 Md. Shafin Ahmed
// Licensed under the MIT License. See LICENSE in the repository root.

#include "kestrel_controller/kestrel_pure_pursuit.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "nav2_core/controller_exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/exceptions.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace kestrel_controller
{

namespace
{
constexpr double kMaxPoseSearchDist = 10.0;  // m along the plan to look for the closest pose
constexpr double kNoSpeedLimit = 0.0;        // nav2_costmap_2d::NO_SPEED_LIMIT
constexpr double kGoalLatchFraction = 0.8;   // latch the goal at this share of the xy tolerance
constexpr double kHeadingDone = 0.05;        // rad, turn to the goal heading counts as done

const char * modeName(Mode m)
{
  switch (m) {
    case Mode::kTrack: return "track";
    case Mode::kRotateToPath: return "rotate_to_path";
    case Mode::kRotateToGoal: return "rotate_to_goal";
  }
  return "?";
}
}  // namespace

void KestrelPurePursuit::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;
  auto node = node_.lock();
  if (!node) {
    throw nav2_core::ControllerException("KestrelPurePursuit: unable to lock the parent node");
  }
  name_ = name;
  tf_ = tf;
  costmap_ros_ = costmap_ros;
  collision_checker_.setCostmap(costmap_ros_->getCostmap());
  logger_ = node->get_logger();
  clock_ = node->get_clock();
  robot_frame_ = costmap_ros_->getBaseFrameID();

  declareAndLoadParams();
  param_handler_ = node->add_on_set_parameters_callback(
    std::bind(&KestrelPurePursuit::onParamChange, this, std::placeholders::_1));

  carrot_pub_ = node->create_publisher<geometry_msgs::msg::PointStamped>("lookahead_point", 1);
  local_plan_pub_ = node->create_publisher<nav_msgs::msg::Path>("local_plan", 1);
  mode_pub_ = node->create_publisher<std_msgs::msg::String>("kestrel_pp_mode", 1);

  RCLCPP_INFO(
    logger_, "KestrelPurePursuit '%s' configured: %.2f m/s, lookahead %.2f-%.2f m, robot frame %s",
    name_.c_str(), cfg_.core.desired_linear_vel, cfg_.core.min_lookahead_dist,
    cfg_.core.max_lookahead_dist, robot_frame_.c_str());
}

std::vector<std::pair<std::string, double *>> paramTable(PluginParams & c)
{
  return {
    {"desired_linear_vel", &c.core.desired_linear_vel},
    {"lookahead_time", &c.core.lookahead_time},
    {"min_lookahead_dist", &c.core.min_lookahead_dist},
    {"max_lookahead_dist", &c.core.max_lookahead_dist},
    {"regulated_linear_scaling_min_radius", &c.core.regulated_min_radius},
    {"regulated_linear_scaling_min_speed", &c.core.regulated_min_speed},
    {"approach_velocity_scaling_dist", &c.core.approach_dist},
    {"min_approach_linear_velocity", &c.core.min_approach_vel},
    {"rotate_to_heading_min_angle", &c.core.rotate_to_heading_min_angle},
    {"rotate_to_heading_angular_vel", &c.core.max_angular_vel},
    {"rotate_gain", &c.core.rotate_gain},
    {"max_angular_accel", &c.core.max_angular_accel},
    {"transform_tolerance", &c.transform_tolerance},
    {"collision_horizon", &c.collision_horizon},
    {"cost_scaling_dist", &c.cost_scaling_dist},
    {"inflation_cost_scaling_factor", &c.inflation_cost_scaling_factor},
  };
}

void KestrelPurePursuit::declareAndLoadParams()
{
  auto node = node_.lock();
  for (const auto & [key, target] : paramTable(cfg_)) {
    const std::string full = name_ + "." + key;
    nav2_util::declare_parameter_if_not_declared(node, full, rclcpp::ParameterValue(*target));
    node->get_parameter(full, *target);
  }
  max_vel_ = cfg_.core.desired_linear_vel;
}

rcl_interfaces::msg::SetParametersResult KestrelPurePursuit::onParamChange(
  const std::vector<rclcpp::Parameter> & params)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  std::lock_guard<std::mutex> lock(mutex_);
  PluginParams next = cfg_;  // validate a copy, then swap it in all at once
  const auto table = paramTable(next);
  const std::string prefix = name_ + ".";
  for (const auto & p : params) {
    const std::string & n = p.get_name();
    if (n.rfind(prefix, 0) != 0 || p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
      continue;
    }
    const std::string key = n.substr(prefix.size());
    const auto it = std::find_if(
      table.begin(), table.end(), [&](const auto & entry) {return entry.first == key;});
    if (it == table.end()) {
      continue;
    }
    if (p.as_double() < 0.0) {
      result.successful = false;
      result.reason = key + " must be >= 0";
      return result;
    }
    *it->second = p.as_double();
  }
  if (next.core.min_lookahead_dist > next.core.max_lookahead_dist) {
    result.successful = false;
    result.reason = "min_lookahead_dist must be <= max_lookahead_dist";
    return result;
  }
  const bool at_full_speed = max_vel_ >= cfg_.core.desired_linear_vel;
  cfg_ = next;
  if (at_full_speed) {
    max_vel_ = cfg_.core.desired_linear_vel;
  }
  return result;
}

void KestrelPurePursuit::cleanup()
{
  carrot_pub_.reset();
  local_plan_pub_.reset();
  mode_pub_.reset();
  param_handler_.reset();
}

void KestrelPurePursuit::activate()
{
  carrot_pub_->on_activate();
  local_plan_pub_->on_activate();
  mode_pub_->on_activate();
}

void KestrelPurePursuit::deactivate()
{
  carrot_pub_->on_deactivate();
  local_plan_pub_->on_deactivate();
  mode_pub_->on_deactivate();
}

void KestrelPurePursuit::setPlan(const nav_msgs::msg::Path & path)
{
  std::lock_guard<std::mutex> lock(mutex_);
  // Nav2 re-sends the plan about once a second; only a new goal resets the goal latch.
  if (!global_plan_.poses.empty() && !path.poses.empty()) {
    const auto & a = global_plan_.poses.back().pose.position;
    const auto & b = path.poses.back().pose.position;
    if (std::hypot(a.x - b.x, a.y - b.y) > 0.05) {
      rotating_to_goal_ = false;
    }
  } else {
    rotating_to_goal_ = false;
  }
  global_plan_ = path;
}

void KestrelPurePursuit::reset()
{
  std::lock_guard<std::mutex> lock(mutex_);
  global_plan_.poses.clear();
  rotating_to_goal_ = false;
}

void KestrelPurePursuit::setSpeedLimit(const double & speed_limit, const bool & percentage)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (speed_limit == kNoSpeedLimit) {
    max_vel_ = cfg_.core.desired_linear_vel;
  } else if (percentage) {
    max_vel_ = cfg_.core.desired_linear_vel * speed_limit / 100.0;
  } else {
    max_vel_ = std::min(speed_limit, cfg_.core.desired_linear_vel);
  }
}

std::vector<Point2D> KestrelPurePursuit::transformPlan(
  double & dist_to_goal, double & goal_yaw_in_robot)
{
  if (global_plan_.poses.empty()) {
    throw nav2_core::InvalidPath("KestrelPurePursuit: received an empty plan");
  }
  geometry_msgs::msg::TransformStamped plan_to_robot;
  try {
    plan_to_robot = tf_->lookupTransform(
      robot_frame_, global_plan_.header.frame_id, tf2::TimePointZero,
      tf2::durationFromSec(cfg_.transform_tolerance));
  } catch (const tf2::TransformException & e) {
    throw nav2_core::ControllerTFError(std::string("KestrelPurePursuit: ") + e.what());
  }

  auto to_robot = [&](const geometry_msgs::msg::Pose & in) {
      geometry_msgs::msg::Pose out;
      tf2::doTransform(in, out, plan_to_robot);
      return out;
    };

  // Closest plan pose to the robot, searching only the next few metres so a plan that loops back
  // past the robot cannot make it skip ahead.
  std::size_t closest = 0;
  double best = std::numeric_limits<double>::max();
  double searched = 0.0;
  for (std::size_t i = 0; i < global_plan_.poses.size(); ++i) {
    if (i > 0) {
      const auto & a = global_plan_.poses[i - 1].pose.position;
      const auto & b = global_plan_.poses[i].pose.position;
      searched += std::hypot(b.x - a.x, b.y - a.y);
      if (searched > kMaxPoseSearchDist) {
        break;
      }
    }
    const auto p = to_robot(global_plan_.poses[i].pose).position;
    const double d = std::hypot(p.x, p.y);
    if (d < best) {
      best = d;
      closest = i;
    }
  }
  global_plan_.poses.erase(global_plan_.poses.begin(), global_plan_.poses.begin() + closest);

  // Robot-frame copy of the next stretch of path (enough for the lookahead and RViz).
  const double keep = 2.0 * cfg_.core.max_lookahead_dist + 1.0;
  std::vector<Point2D> local;
  double along = 0.0;
  dist_to_goal = 0.0;
  for (std::size_t i = 0; i < global_plan_.poses.size(); ++i) {
    if (i > 0) {
      const auto & a = global_plan_.poses[i - 1].pose.position;
      const auto & b = global_plan_.poses[i].pose.position;
      const double step = std::hypot(b.x - a.x, b.y - a.y);
      along += step;
      dist_to_goal += step;
    }
    if (along <= keep) {
      const auto p = to_robot(global_plan_.poses[i].pose).position;
      local.push_back(Point2D{p.x, p.y});
    }
  }
  goal_yaw_in_robot = tf2::getYaw(to_robot(global_plan_.poses.back().pose).orientation);
  return local;
}

double KestrelPurePursuit::obstacleScale(const geometry_msgs::msg::PoseStamped & pose)
{
  auto * costmap = costmap_ros_->getCostmap();
  unsigned int mx = 0;
  unsigned int my = 0;
  if (!costmap->worldToMap(pose.pose.position.x, pose.pose.position.y, mx, my)) {
    return 1.0;
  }
  const unsigned char cost = costmap->getCost(mx, my);
  if (cost == nav2_costmap_2d::FREE_SPACE || cost == nav2_costmap_2d::NO_INFORMATION) {
    return 1.0;
  }
  if (cost >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
    return 0.0;
  }
  // Invert the inflation layer: cost = 252 * exp(-k * (d - inscribed_radius)).
  const double inscribed = costmap_ros_->getLayeredCostmap()->getInscribedRadius();
  const double k = std::max(1e-3, cfg_.inflation_cost_scaling_factor);
  const double dist = inscribed - std::log(static_cast<double>(cost) / 252.0) / k;
  return dist >= cfg_.cost_scaling_dist ? 1.0 : std::max(0.0, dist / cfg_.cost_scaling_dist);
}

bool KestrelPurePursuit::commandIsSafe(
  const geometry_msgs::msg::PoseStamped & pose, const Command & cmd)
{
  const auto footprint = costmap_ros_->getRobotFootprint();
  const double x0 = pose.pose.position.x;
  const double y0 = pose.pose.position.y;
  const double th0 = tf2::getYaw(pose.pose.orientation);
  auto lethal = [&](double x, double y, double th) {
      const double c = collision_checker_.footprintCostAtPose(x, y, th, footprint);
      return c >= nav2_costmap_2d::LETHAL_OBSTACLE && c != nav2_costmap_2d::NO_INFORMATION;
    };

  if (cmd.mode != Mode::kTrack) {
    // On-the-spot turn: sweep the footprint through the angle we are about to turn.
    const double sweep = std::min(std::fabs(cmd.w) * cfg_.collision_horizon, M_PI);
    for (double a = 0.1; a <= sweep; a += 0.1) {
      if (lethal(x0, y0, th0 + std::copysign(a, cmd.w))) {
        return false;
      }
    }
    return true;
  }

  // Arc: integrate (v, w) forward until the carrot or the horizon, one footprint every ~cell.
  const double v = std::max(cmd.v, 1e-3);
  const double carrot_dist = std::hypot(cmd.carrot.x, cmd.carrot.y);
  const double t_end = std::min(cfg_.collision_horizon, carrot_dist / v);
  const double dt = std::max(0.02, costmap_ros_->getCostmap()->getResolution() / v);
  double x = x0;
  double y = y0;
  double th = th0;
  for (double t = dt; t <= t_end + 1e-9; t += dt) {
    th += cmd.w * dt;
    x += cmd.v * std::cos(th) * dt;
    y += cmd.v * std::sin(th) * dt;
    if (lethal(x, y, th)) {
      return false;
    }
  }
  return true;
}

void KestrelPurePursuit::publishDebug(const std::vector<Point2D> & local, const Command & cmd)
{
  const auto stamp = clock_->now();
  if (carrot_pub_->is_activated() && carrot_pub_->get_subscription_count() > 0) {
    geometry_msgs::msg::PointStamped c;
    c.header.frame_id = robot_frame_;
    c.header.stamp = stamp;
    c.point.x = cmd.carrot.x;
    c.point.y = cmd.carrot.y;
    carrot_pub_->publish(c);
  }
  if (local_plan_pub_->is_activated() && local_plan_pub_->get_subscription_count() > 0) {
    nav_msgs::msg::Path path;
    path.header.frame_id = robot_frame_;
    path.header.stamp = stamp;
    for (const auto & p : local) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = path.header;
      ps.pose.position.x = p.x;
      ps.pose.position.y = p.y;
      ps.pose.orientation.w = 1.0;
      path.poses.push_back(ps);
    }
    local_plan_pub_->publish(path);
  }
  if (cmd.mode != last_mode_ && mode_pub_->is_activated()) {
    std_msgs::msg::String m;
    m.data = modeName(cmd.mode);
    mode_pub_->publish(m);
  }
}

geometry_msgs::msg::TwistStamped KestrelPurePursuit::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * goal_checker)
{
  std::lock_guard<std::mutex> lock(mutex_);
  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> costmap_lock(
    *(costmap_ros_->getCostmap()->getMutex()));

  double dist_to_goal = 0.0;
  double goal_yaw = 0.0;
  const std::vector<Point2D> local = transformPlan(dist_to_goal, goal_yaw);

  // Goal position tolerance comes from the goal checker so the two always agree.
  double xy_tolerance = 0.25;
  if (goal_checker) {
    geometry_msgs::msg::Pose pose_tol;
    geometry_msgs::msg::Twist vel_tol;
    if (goal_checker->getTolerances(pose_tol, vel_tol)) {
      xy_tolerance = pose_tol.position.x;
    }
  }
  // Goal latch with a margin. Latch at 80 % of the tolerance so localization wobble of a cm
  // cannot leave us "at the goal" here but outside the goal checker's tolerance. If the turn to
  // the goal heading is done and we are still outside the tolerance, unlatch and creep closer
  // (sitting still would trip the progress checker).
  const Point2D goal = local.empty() ? Point2D{} : local.back();
  const double goal_dist = std::hypot(goal.x, goal.y);
  const bool goal_in_local = dist_to_goal <= 2.0 * cfg_.core.max_lookahead_dist + 1.0;
  const bool reached = goal_in_local && goal_dist < kGoalLatchFraction * xy_tolerance;
  const bool turned_but_outside =
    goal_dist > xy_tolerance && std::fabs(normalizeAngle(goal_yaw)) < kHeadingDone;
  if (!rotating_to_goal_ && reached) {
    rotating_to_goal_ = true;
  }
  if (rotating_to_goal_ && turned_but_outside) {
    rotating_to_goal_ = false;
  }

  const Command cmd = computeCommand(
    cfg_.core, local, velocity.linear.x, dist_to_goal, rotating_to_goal_, goal_yaw, max_vel_,
    obstacleScale(pose));

  if (!commandIsSafe(pose, cmd)) {
    throw nav2_core::NoValidControl(
            "KestrelPurePursuit: the footprint would hit an obstacle within the collision horizon");
  }

  publishDebug(local, cmd);
  if (cmd.mode != last_mode_) {
    RCLCPP_DEBUG(logger_, "KestrelPurePursuit mode: %s", modeName(cmd.mode));
    last_mode_ = cmd.mode;
  }

  geometry_msgs::msg::TwistStamped out;
  out.header.frame_id = pose.header.frame_id;
  out.header.stamp = clock_->now();
  out.twist.linear.x = cmd.v;
  out.twist.angular.z = cmd.w;
  return out;
}

}  // namespace kestrel_controller

PLUGINLIB_EXPORT_CLASS(kestrel_controller::KestrelPurePursuit, nav2_core::Controller)
