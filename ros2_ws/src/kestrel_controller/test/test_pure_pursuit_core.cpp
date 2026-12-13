// Copyright 2026 Md. Shafin Ahmed
// Licensed under the MIT License. See LICENSE in the repository root.

// Unit tests for the Kestrel Pure Pursuit control law (no ROS needed).

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "kestrel_controller/pure_pursuit_core.hpp"

using kestrel_controller::Command;
using kestrel_controller::Mode;
using kestrel_controller::Params;
using kestrel_controller::Point2D;

namespace
{
std::vector<Point2D> straightPath(double length, double y = 0.0, double step = 0.05)
{
  std::vector<Point2D> path;
  for (double x = 0.0; x <= length + 1e-9; x += step) {
    path.push_back(Point2D{x, y});
  }
  return path;
}
}  // namespace

TEST(Lookahead, ScalesWithSpeedAndClamps)
{
  Params p;  // time 1.5 s, clamp [0.3, 0.9]
  EXPECT_DOUBLE_EQ(kestrel_controller::lookaheadDistance(p, 0.0), 0.3);
  EXPECT_DOUBLE_EQ(kestrel_controller::lookaheadDistance(p, 0.4), 0.6);
  EXPECT_DOUBLE_EQ(kestrel_controller::lookaheadDistance(p, 2.0), 0.9);
  EXPECT_DOUBLE_EQ(kestrel_controller::lookaheadDistance(p, -0.4), 0.6);  // reversing: |v|
}

TEST(FindCarrot, InterpolatesExactlyOnTheCircle)
{
  // Points every 0.3 m: the 0.5 m circle crosses between samples, so the carrot must be
  // interpolated rather than snapped to a path point.
  const std::vector<Point2D> path = {{0.0, 0.0}, {0.3, 0.0}, {0.6, 0.0}, {0.9, 0.0}};
  const Point2D c = kestrel_controller::findCarrot(path, 0.5);
  EXPECT_NEAR(c.x, 0.5, 1e-9);
  EXPECT_NEAR(c.y, 0.0, 1e-9);
}

TEST(FindCarrot, LateralOffsetPath)
{
  // Path parallel to x at y = 0.3; lookahead 0.5 -> carrot at x = 0.4 (3-4-5 triangle).
  const Point2D c = kestrel_controller::findCarrot(straightPath(2.0, 0.3), 0.5);
  EXPECT_NEAR(std::hypot(c.x, c.y), 0.5, 1e-9);
  EXPECT_NEAR(c.x, 0.4, 1e-9);
  EXPECT_NEAR(c.y, 0.3, 1e-9);
}

TEST(FindCarrot, ShortPathReturnsLastPointAndFarPathReturnsFirst)
{
  const Point2D end = kestrel_controller::findCarrot(straightPath(0.2), 0.5);
  EXPECT_NEAR(end.x, 0.2, 1e-9);
  // Robot 1 m off the path: aim at the path start instead of searching further along.
  const std::vector<Point2D> far = {{0.0, 1.0}, {1.0, 1.0}};
  const Point2D first = kestrel_controller::findCarrot(far, 0.5);
  EXPECT_NEAR(first.y, 1.0, 1e-9);
  EXPECT_NEAR(first.x, 0.0, 1e-9);
  EXPECT_NEAR(kestrel_controller::findCarrot({}, 0.5).x, 0.0, 1e-9);
}

TEST(Curvature, SignAndMagnitude)
{
  EXPECT_DOUBLE_EQ(kestrel_controller::curvatureTo({1.0, 0.0}), 0.0);
  // Point (1, 1): circle through origin tangent to +x with radius 1 -> curvature +1 (left).
  EXPECT_NEAR(kestrel_controller::curvatureTo({1.0, 1.0}), 1.0, 1e-12);
  EXPECT_NEAR(kestrel_controller::curvatureTo({1.0, -1.0}), -1.0, 1e-12);
  EXPECT_DOUBLE_EQ(kestrel_controller::curvatureTo({0.0, 0.0}), 0.0);  // no divide by zero
}

TEST(Regulation, FullSpeedOnStraightOpenPath)
{
  Params p;
  EXPECT_DOUBLE_EQ(kestrel_controller::regulateLinearVelocity(p, 0.5, 0.0, 5.0, 1.0), 0.5);
}

TEST(Regulation, TightTurnSlowsDownButNotBelowFloor)
{
  Params p;  // min radius 0.9, floor 0.25
  // radius 0.6 -> 0.5 * 0.6 / 0.9 = 0.333
  EXPECT_NEAR(kestrel_controller::regulateLinearVelocity(p, 0.5, 1.0 / 0.6, 5.0, 1.0), 1.0 / 3.0,
    1e-9);
  // radius 0.1 -> would be 0.056, floored at 0.25
  EXPECT_DOUBLE_EQ(kestrel_controller::regulateLinearVelocity(p, 0.5, 10.0, 5.0, 1.0), 0.25);
}

TEST(Regulation, ObstacleAndApproach)
{
  Params p;
  EXPECT_DOUBLE_EQ(kestrel_controller::regulateLinearVelocity(p, 0.5, 0.0, 5.0, 0.6), 0.3);
  // 0.3 m from the goal with approach dist 0.6 -> half speed
  EXPECT_DOUBLE_EQ(kestrel_controller::regulateLinearVelocity(p, 0.5, 0.0, 0.3, 1.0), 0.25);
  // at the goal: min approach speed, so the robot still creeps into the tolerance
  EXPECT_DOUBLE_EQ(kestrel_controller::regulateLinearVelocity(p, 0.5, 0.0, 0.0, 1.0), 0.08);
  // a speed limit below the floor wins over the floor
  EXPECT_DOUBLE_EQ(kestrel_controller::regulateLinearVelocity(p, 0.1, 10.0, 5.0, 0.0), 0.1);
}

TEST(RotateInPlace, ProportionalClippedAndBraking)
{
  Params p;  // gain 2.5, max 1.2 rad/s, accel 2.5
  EXPECT_DOUBLE_EQ(kestrel_controller::rotateInPlace(p, 2.0), 1.2);
  EXPECT_DOUBLE_EQ(kestrel_controller::rotateInPlace(p, -2.0), -1.2);
  // 0.1 rad: gain gives 0.25, braking sqrt(2*2.5*0.1) = 0.707 -> 0.25
  EXPECT_NEAR(kestrel_controller::rotateInPlace(p, 0.1), 0.25, 1e-12);
  // wraps: +3.5 rad is the same as -2.78 rad, so turn the short way (negative)
  EXPECT_LT(kestrel_controller::rotateInPlace(p, 3.5), 0.0);
  EXPECT_DOUBLE_EQ(kestrel_controller::rotateInPlace(p, 0.0), 0.0);
}

TEST(Command, StraightPathDrivesStraight)
{
  Params p;
  const Command c = kestrel_controller::computeCommand(p, straightPath(5.0), 0.5, 5.0, false, 0.0,
      0.5, 1.0);
  EXPECT_EQ(c.mode, Mode::kTrack);
  EXPECT_DOUBLE_EQ(c.v, 0.5);
  EXPECT_NEAR(c.w, 0.0, 1e-12);
}

TEST(Command, PathToTheLeftTurnsLeft)
{
  Params p;
  const Command c = kestrel_controller::computeCommand(p, straightPath(5.0, 0.2), 0.5, 5.0, false,
      0.0, 0.5, 1.0);
  EXPECT_EQ(c.mode, Mode::kTrack);
  EXPECT_GT(c.w, 0.0);
  EXPECT_NEAR(c.w, c.v * c.curvature, 1e-12);
}

TEST(Command, PathBehindTurnsOnTheSpot)
{
  Params p;
  std::vector<Point2D> behind;
  for (double x = 0.0; x >= -3.0; x -= 0.05) {
    behind.push_back(Point2D{x, 0.01});
  }
  const Command c = kestrel_controller::computeCommand(p, behind, 0.0, 3.0, false, 0.0, 0.5, 1.0);
  EXPECT_EQ(c.mode, Mode::kRotateToPath);
  EXPECT_DOUBLE_EQ(c.v, 0.0);
  EXPECT_DOUBLE_EQ(std::fabs(c.w), p.max_angular_vel);
}

TEST(Command, AtGoalRotatesToGoalHeadingOnly)
{
  Params p;
  const Command c = kestrel_controller::computeCommand(p, straightPath(0.02), 0.0, 0.02, true,
      -1.0, 0.5, 1.0);
  EXPECT_EQ(c.mode, Mode::kRotateToGoal);
  EXPECT_DOUBLE_EQ(c.v, 0.0);
  EXPECT_LT(c.w, 0.0);
}

TEST(Command, CloseGoalToTheSideDoesNotSpin)
{
  // Goal 8 cm away at 60 degrees: its bearing is unreliable that close, so keep tracking.
  Params p;
  const std::vector<Point2D> path = {{0.0, 0.0}, {0.04, 0.069}};
  const Command c = kestrel_controller::computeCommand(p, path, 0.1, 0.08, false, 0.0, 0.5, 1.0);
  EXPECT_EQ(c.mode, Mode::kTrack);
  EXPECT_GT(c.v, 0.0);
  EXPECT_LE(std::fabs(c.w), p.max_angular_vel + 1e-12);
}

TEST(Command, SaturatedTurnKeepsTheArc)
{
  // Very tight arc: w would exceed the limit, so v must drop to keep w / v = curvature.
  // Carrot 0.3 m away at 0.5 rad (under the 0.6 rad turn-on-the-spot angle): curvature 3.2 /m,
  // so 0.5 m/s would need 1.6 rad/s > 1.2 limit.
  Params p;
  p.regulated_min_speed = 0.5;  // disable the turn slow-down to force saturation
  const std::vector<Point2D> path = {{0.0, 0.0}, {std::cos(0.5), std::sin(0.5)}};
  const Command c = kestrel_controller::computeCommand(p, path, 0.0, 5.0, false, 0.0, 0.5, 1.0);
  ASSERT_EQ(c.mode, Mode::kTrack);
  EXPECT_NEAR(std::fabs(c.w), p.max_angular_vel, 1e-12);
  EXPECT_NEAR(c.w / c.v, c.curvature, 1e-9);
}

TEST(PathLength, SumsSegments)
{
  EXPECT_NEAR(kestrel_controller::pathLength({{0, 0}, {3, 4}, {3, 5}}), 6.0, 1e-12);
  EXPECT_DOUBLE_EQ(kestrel_controller::pathLength({}), 0.0);
}
