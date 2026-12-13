// Copyright 2026 Md. Shafin Ahmed
// Licensed under the MIT License. See LICENSE in the repository root.

// Kestrel Pure Pursuit: the control law, with no ROS types so it can be unit-tested directly.
//
// Everything here works in the robot frame (x forward, y left, metres / radians). The Nav2
// plugin (kestrel_pure_pursuit.hpp) transforms the plan into that frame, calls computeCommand()
// and checks the result for collisions on the costmap.

#ifndef KESTREL_CONTROLLER__PURE_PURSUIT_CORE_HPP_
#define KESTREL_CONTROLLER__PURE_PURSUIT_CORE_HPP_

#include <vector>

namespace kestrel_controller
{

struct Point2D
{
  double x{0.0};
  double y{0.0};
};

struct Params
{
  double desired_linear_vel{0.5};          // m/s, cruise speed on straight path
  double lookahead_time{1.5};              // s, lookahead = speed * time ...
  double min_lookahead_dist{0.3};          // m  ... clamped to [min, max]
  double max_lookahead_dist{0.9};          // m
  double regulated_min_radius{0.9};        // m, below this turning radius the robot slows down
  double regulated_min_speed{0.25};        // m/s, floor for the turn / obstacle slow-down
  double approach_dist{0.6};               // m, start slowing down this far from the goal
  double min_approach_vel{0.08};           // m/s, but never slower than this until the goal
  double rotate_to_heading_min_angle{0.6};  // rad, turn on the spot if the carrot is further off
  double max_angular_vel{1.2};             // rad/s
  double rotate_gain{2.5};                 // 1/s, on-the-spot turn: w = gain * heading error
  double max_angular_accel{2.5};           // rad/s^2, used to brake turns before the target angle
};

enum class Mode
{
  kTrack,          // follow the arc to the carrot
  kRotateToPath,   // carrot is behind or far to the side: turn on the spot first
  kRotateToGoal,   // at the goal position: turn on the spot to the goal heading
};

struct Command
{
  double v{0.0};          // m/s
  double w{0.0};          // rad/s
  Mode mode{Mode::kTrack};
  Point2D carrot;         // lookahead point used (robot frame)
  double curvature{0.0};  // 1/m of the arc to the carrot
};

// Wraps an angle to [-pi, pi].
double normalizeAngle(double a);

// Lookahead distance for the current speed: speed * lookahead_time, clamped to [min, max].
double lookaheadDistance(const Params & p, double speed);

// The point on the path at distance `lookahead` from the robot (the origin). Walks the path from
// its first point and returns the exact intersection of the lookahead circle with the first
// segment that leaves the circle. If the whole path is inside the circle, returns its last point.
Point2D findCarrot(const std::vector<Point2D> & path, double lookahead);

// Curvature of the circular arc from the robot (origin, heading +x) through p: 2*y / |p|^2.
double curvatureTo(const Point2D & p);

// Length along the path from its first point to its last.
double pathLength(const std::vector<Point2D> & path);

// Forward speed after the three slow-downs:
//   turns:      radius 1/|curvature| below regulated_min_radius scales speed down proportionally
//   obstacles:  cost_scale in (0, 1] from the plugin (1 = nothing close)
//   approach:   within approach_dist of the goal speed falls linearly, floored at min_approach_vel
// `max_vel` is desired_linear_vel after any external speed limit.
double regulateLinearVelocity(
  const Params & p, double max_vel, double curvature, double dist_to_goal, double cost_scale);

// Angular speed for an on-the-spot turn to cancel `angle_error`: proportional, clipped to
// max_angular_vel, and limited to sqrt(2 * accel * |error|) so it can brake in time.
double rotateInPlace(const Params & p, double angle_error);

// The full control law for one cycle.
//   path            plan in the robot frame, starting at the closest point to the robot
//   current_speed   measured forward speed (sets the lookahead distance)
//   dist_to_goal    remaining path length
//   at_goal_xy      robot is within the goal position tolerance
//   goal_yaw_error  goal heading minus robot heading (rad)
//   max_vel         desired_linear_vel after the speed limit
//   cost_scale      obstacle slow-down factor (see regulateLinearVelocity)
Command computeCommand(
  const Params & p, const std::vector<Point2D> & path, double current_speed,
  double dist_to_goal, bool at_goal_xy, double goal_yaw_error, double max_vel,
  double cost_scale);

}  // namespace kestrel_controller

#endif  // KESTREL_CONTROLLER__PURE_PURSUIT_CORE_HPP_
