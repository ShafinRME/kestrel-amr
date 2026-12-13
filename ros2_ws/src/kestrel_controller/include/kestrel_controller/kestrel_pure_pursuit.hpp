// Copyright 2026 Md. Shafin Ahmed
// Licensed under the MIT License. See LICENSE in the repository root.

// Kestrel Pure Pursuit: Nav2 controller plugin (nav2_core::Controller) around pure_pursuit_core.
//
// Each control cycle (20 Hz):
//   1. prune the global plan up to the point closest to the robot
//   2. transform the next few metres of it into the robot frame
//   3. computeCommand(): carrot, curvature, turn / obstacle / approach slow-downs, or turn on spot
//   4. simulate the command forward on the local costmap with the robot footprint; refuse it
//      (nav2_core::NoValidControl) if the footprint would hit an obstacle
// Debug output: lookahead_point (PointStamped), local_plan (Path), kestrel_pp_mode (String).

#ifndef KESTREL_CONTROLLER__KESTREL_PURE_PURSUIT_HPP_
#define KESTREL_CONTROLLER__KESTREL_PURE_PURSUIT_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "kestrel_controller/pure_pursuit_core.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"

namespace kestrel_controller
{

// Everything tunable: the control law (core) plus what only the plugin uses.
struct PluginParams
{
  Params core;
  double transform_tolerance{0.2};            // s, max TF age for the plan transform
  double collision_horizon{1.0};              // s of motion checked against the costmap
  double cost_scaling_dist{0.4};              // m, slow down when an obstacle is this close
  double inflation_cost_scaling_factor{3.0};  // must match the costmap inflation layer
};

// ROS parameter name (under the plugin name) -> field, shared by load and live update.
std::vector<std::pair<std::string, double *>> paramTable(PluginParams & c);

class KestrelPurePursuit : public nav2_core::Controller
{
public:
  KestrelPurePursuit() = default;
  ~KestrelPurePursuit() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
  void cleanup() override;
  void activate() override;
  void deactivate() override;

  void setPlan(const nav_msgs::msg::Path & path) override;
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;
  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;
  void reset() override;

private:
  // Robot-frame copy of the plan ahead of the robot (also prunes passed poses from the plan).
  std::vector<Point2D> transformPlan(double & dist_to_goal, double & goal_yaw_in_robot);
  // 1.0 when nothing is near, falling to 0 as the closest obstacle (from inflation cost) nears.
  double obstacleScale(const geometry_msgs::msg::PoseStamped & pose);
  // True if driving (v, w) for collision_horizon seconds stays clear of lethal cost.
  bool commandIsSafe(const geometry_msgs::msg::PoseStamped & pose, const Command & cmd);
  void declareAndLoadParams();
  rcl_interfaces::msg::SetParametersResult onParamChange(
    const std::vector<rclcpp::Parameter> & params);
  void publishDebug(const std::vector<Point2D> & local, const Command & cmd);

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::string name_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *> collision_checker_;
  rclcpp::Logger logger_{rclcpp::get_logger("KestrelPurePursuit")};
  rclcpp::Clock::SharedPtr clock_;
  std::string robot_frame_;

  std::mutex mutex_;  // params_, speed limit and plan: parameter callbacks run on another thread
  PluginParams cfg_;
  double max_vel_{0.5};                 // desired_linear_vel after setSpeedLimit
  nav_msgs::msg::Path global_plan_;
  bool rotating_to_goal_{false};        // latched so AMCL jitter cannot restart the approach
  Mode last_mode_{Mode::kTrack};

  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::PointStamped>::SharedPtr carrot_pub_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr local_plan_pub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr mode_pub_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_handler_;
};

}  // namespace kestrel_controller

#endif  // KESTREL_CONTROLLER__KESTREL_PURE_PURSUIT_HPP_
