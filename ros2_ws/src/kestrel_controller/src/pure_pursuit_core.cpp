// Copyright 2026 Md. Shafin Ahmed
// Licensed under the MIT License. See LICENSE in the repository root.

#include "kestrel_controller/pure_pursuit_core.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace kestrel_controller
{

double normalizeAngle(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

double lookaheadDistance(const Params & p, double speed)
{
  return std::clamp(std::fabs(speed) * p.lookahead_time, p.min_lookahead_dist,
      p.max_lookahead_dist);
}

Point2D findCarrot(const std::vector<Point2D> & path, double lookahead)
{
  if (path.empty()) {
    return Point2D{};
  }
  const double r2 = lookahead * lookahead;
  for (std::size_t i = 0; i < path.size(); ++i) {
    const Point2D & b = path[i];
    if (b.x * b.x + b.y * b.y < r2) {
      continue;  // still inside the circle
    }
    if (i == 0) {
      return b;  // robot is off the path by more than the lookahead: aim at the path start
    }
    // Segment a -> b crosses the circle. Solve |a + t (b - a)| = r for t in [0, 1].
    const Point2D & a = path[i - 1];
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double qa = dx * dx + dy * dy;
    const double qb = 2.0 * (a.x * dx + a.y * dy);
    const double qc = a.x * a.x + a.y * a.y - r2;  // < 0 because a is inside
    const double disc = std::max(0.0, qb * qb - 4.0 * qa * qc);
    const double t = qa > 1e-12 ? std::clamp((-qb + std::sqrt(disc)) / (2.0 * qa), 0.0, 1.0) : 1.0;
    return Point2D{a.x + t * dx, a.y + t * dy};
  }
  return path.back();
}

double curvatureTo(const Point2D & p)
{
  const double d2 = p.x * p.x + p.y * p.y;
  return d2 > 1e-9 ? 2.0 * p.y / d2 : 0.0;
}

double pathLength(const std::vector<Point2D> & path)
{
  double len = 0.0;
  for (std::size_t i = 1; i < path.size(); ++i) {
    len += std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y);
  }
  return len;
}

double regulateLinearVelocity(
  const Params & p, double max_vel, double curvature, double dist_to_goal, double cost_scale)
{
  double v = max_vel;
  const double floor = std::min(p.regulated_min_speed, max_vel);

  // Tight turn: scale with the turning radius.
  const double k = std::fabs(curvature);
  if (k > 1e-6) {
    const double radius = 1.0 / k;
    if (radius < p.regulated_min_radius) {
      v = std::max(floor, v * radius / p.regulated_min_radius);
    }
  }
  // Close to an obstacle.
  if (cost_scale < 1.0) {
    v = std::max(floor, v * std::max(0.0, cost_scale));
  }
  // Approaching the goal: slow down linearly so the goal checker can stop us within tolerance.
  if (dist_to_goal < p.approach_dist && p.approach_dist > 1e-6) {
    const double approach = std::max(p.min_approach_vel, max_vel * dist_to_goal / p.approach_dist);
    v = std::min(v, approach);
  }
  return std::clamp(v, 0.0, max_vel);
}

double rotateInPlace(const Params & p, double angle_error)
{
  const double err = normalizeAngle(angle_error);
  const double braking = std::sqrt(2.0 * p.max_angular_accel * std::fabs(err));
  const double w = std::min({p.rotate_gain * std::fabs(err), p.max_angular_vel, braking});
  return std::copysign(w, err);
}

Command computeCommand(
  const Params & p, const std::vector<Point2D> & path, double current_speed,
  double dist_to_goal, bool at_goal_xy, double goal_yaw_error, double max_vel,
  double cost_scale)
{
  Command cmd;
  if (at_goal_xy) {
    cmd.mode = Mode::kRotateToGoal;
    cmd.w = rotateInPlace(p, goal_yaw_error);
    return cmd;
  }

  cmd.carrot = findCarrot(path, lookaheadDistance(p, current_speed));
  const double heading_to_carrot = std::atan2(cmd.carrot.y, cmd.carrot.x);
  // Near the goal the carrot is the goal itself and sits a few cm away, so its bearing swings
  // wildly with small position errors. Only turn on the spot for it if it is far enough away or
  // behind us (we drove past it); otherwise keep tracking, which gives a slow, tight arc.
  const double carrot_dist = std::hypot(cmd.carrot.x, cmd.carrot.y);
  const bool bearing_reliable = carrot_dist >= 0.5 * p.min_lookahead_dist || cmd.carrot.x < 0.0;
  if (bearing_reliable && std::fabs(heading_to_carrot) > p.rotate_to_heading_min_angle) {
    cmd.mode = Mode::kRotateToPath;
    cmd.w = rotateInPlace(p, heading_to_carrot);
    return cmd;
  }

  cmd.mode = Mode::kTrack;
  cmd.curvature = curvatureTo(cmd.carrot);
  cmd.v = regulateLinearVelocity(p, max_vel, cmd.curvature, dist_to_goal, cost_scale);
  cmd.w = cmd.v * cmd.curvature;
  // If the turn rate saturates, slow down instead so the robot stays on the same arc.
  if (std::fabs(cmd.w) > p.max_angular_vel) {
    cmd.w = std::copysign(p.max_angular_vel, cmd.w);
    cmd.v = p.max_angular_vel / std::fabs(cmd.curvature);
  }
  return cmd;
}

}  // namespace kestrel_controller
