// Copyright 2026 Datamentors. Licensed under the Apache License, Version 2.0.
// Behaviour tests of the navigation core (no ROS, no robot, no sockets).
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "g1_sonic_nav_bridge/nav_core.hpp"

using g1_sonic_nav::Mode;
using g1_sonic_nav::NavCore;
using g1_sonic_nav::NavParams;
using g1_sonic_nav::PlannerCommand;

namespace
{
constexpr double kDt = 0.1;
constexpr double kPi = 3.14159265358979323846;

int32_t M(Mode m) {return static_cast<int32_t>(m);}

struct Rig
{
  explicit Rig(NavParams p = NavParams())
  : core(p) {}
  // Feed a command and tick once, 0.1 s later (10 Hz).
  PlannerCommand Step(double vx, double vy, double wz)
  {
    t += kDt;
    core.OnCmdVel(vx, vy, wz, t);
    auto c = core.Tick(t);
    EXPECT_TRUE(c.has_value());
    return c.value_or(PlannerCommand());
  }
  PlannerCommand Idle()   // tick without any new cmd_vel
  {
    t += kDt;
    auto c = core.Tick(t);
    EXPECT_TRUE(c.has_value());
    return c.value_or(PlannerCommand());
  }
  void Heading(double yaw) {core.OnHeading(yaw, t);}
  NavCore core;
  double t = 0.0;
};

double Facing(const PlannerCommand & c) {return std::atan2(c.facing[1], c.facing[0]);}
}  // namespace

TEST(NavCore, DisarmedProducesNothing)
{
  Rig r;
  r.core.OnCmdVel(0.3, 0, 0, 0.0);
  EXPECT_FALSE(r.core.Tick(0.1).has_value());
}

TEST(NavCore, ArmedWithoutCommandIsIdleWithUnitFacing)
{
  Rig r;
  r.core.Arm(0.0);
  const auto c = r.Idle();
  EXPECT_EQ(c.mode, M(Mode::kIdle));
  EXPECT_EQ(c.movement[0], 0.f);
  EXPECT_EQ(c.speed, -1.f);
  EXPECT_NEAR(std::hypot(c.facing[0], c.facing[1]), 1.0, 1e-6);
}

TEST(NavCore, ForwardWalksSlowWalkAtTheFloorThenRamps)
{
  Rig r;
  r.Heading(0.0);
  r.core.Arm(r.t);
  auto c = r.Step(0.4, 0, 0);
  EXPECT_EQ(c.mode, M(Mode::kSlowWalk));
  EXPECT_NEAR(c.movement[0], 1.0, 1e-6);
  EXPECT_NEAR(c.movement[1], 0.0, 1e-6);
  EXPECT_NEAR(c.speed, 0.20, 1e-6);  // starts at the SLOW_WALK floor, never below it
  float last = c.speed;
  for (int i = 0; i < 20; ++i) {
    c = r.Step(0.4, 0, 0);
    EXPECT_GE(c.speed, last - 1e-6f);  // monotonic ramp up
    EXPECT_GE(c.speed, 0.20f);
    last = c.speed;
  }
  EXPECT_NEAR(last, 0.40, 1e-6);
}

TEST(NavCore, SpeedIsCapped)
{
  Rig r;
  r.core.Arm(0.0);
  PlannerCommand c;
  for (int i = 0; i < 30; ++i) {c = r.Step(2.0, 0, 0);}
  EXPECT_NEAR(c.speed, NavParams().speed_cap, 1e-6);
  EXPECT_NEAR(NavParams().speed_cap, 0.60, 1e-9);   // the G1 profile's cruise limit (SLOW_WALK tops out at 0.8)
}

TEST(NavCore, BelowTheFloorIsIdle)
{
  Rig r;
  r.core.Arm(0.0);
  const auto c = r.Step(0.1, 0, 0);
  EXPECT_EQ(c.mode, M(Mode::kIdle));
  EXPECT_EQ(c.speed, -1.f);
}

TEST(NavCore, WalkingHysteresisKeepsWalkingJustBelowTheFloor)
{
  Rig r;
  r.core.Arm(0.0);
  r.Step(0.3, 0, 0);
  EXPECT_EQ(r.Step(0.15, 0, 0).mode, M(Mode::kSlowWalk));  // 0.15 >= 0.2 * 0.6
  EXPECT_EQ(r.Step(0.05, 0, 0).mode, M(Mode::kIdle));      // clearly below: stop
}

TEST(NavCore, StaleCmdVelGivesExplicitIdle)
{
  Rig r;
  r.core.Arm(0.0);
  for (int i = 0; i < 5; ++i) {r.Step(0.3, 0, 0);}
  r.t += 0.1;  // 0.1 s old: still fresh
  EXPECT_EQ(r.core.Tick(r.t)->mode, M(Mode::kSlowWalk));
  r.t += 0.3;  // now > stale_timeout (0.25 s)
  const auto c = r.core.Tick(r.t);
  ASSERT_TRUE(c.has_value());
  EXPECT_EQ(c->mode, M(Mode::kIdle));
  EXPECT_EQ(c->movement[0], 0.f);
  EXPECT_EQ(c->speed, -1.f);
}

TEST(NavCore, NonFiniteCommandIsTreatedAsZero)
{
  Rig r;
  r.core.Arm(0.0);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const auto c = r.Step(nan, std::numeric_limits<double>::infinity(), nan);
  EXPECT_EQ(c.mode, M(Mode::kIdle));
}

TEST(NavCore, BodyForwardIsRotatedByTheMeasuredHeading)
{
  Rig r;
  r.Heading(1.0);          // odometry yaw at arm = planner zero
  r.core.Arm(r.t);
  r.Heading(1.0 + kPi / 2);  // robot has turned 90 deg left since
  const auto c = r.Step(0.3, 0, 0);
  EXPECT_EQ(c.mode, M(Mode::kSlowWalk));
  EXPECT_NEAR(c.movement[0], 0.0, 1e-5);
  EXPECT_NEAR(c.movement[1], 1.0, 1e-5);  // forward of a robot facing +y(planner)
}

TEST(NavCore, LateralLeftUsesThePerpendicularOfTheHeading)
{
  Rig r;
  r.Heading(0.0);
  r.core.Arm(r.t);
  const auto c = r.Step(0.0, 0.3, 0);  // pure strafe left
  EXPECT_EQ(c.mode, M(Mode::kSlowWalk));
  EXPECT_NEAR(c.movement[0], 0.0, 1e-5);
  EXPECT_NEAR(c.movement[1], 1.0, 1e-5);
}

TEST(NavCore, ArmCapturesThePlannerZeroAtThatHeading)
{
  Rig r;
  r.Heading(2.0);
  r.core.Arm(r.t);
  // robot still at yaw 2.0 = planner heading 0: forward = +x of the planner frame
  const auto c = r.Step(0.3, 0, 0);
  EXPECT_NEAR(c.movement[0], 1.0, 1e-5);
  EXPECT_NEAR(c.movement[1], 0.0, 1e-5);
}

TEST(NavCore, ArmWithoutHeadingTakesTheFirstOne)
{
  Rig r;
  r.core.Arm(r.t);       // no odometry yet
  r.Heading(0.7);        // first heading defines the zero
  const auto c = r.Step(0.3, 0, 0);
  EXPECT_NEAR(c.movement[0], 1.0, 1e-5);
  EXPECT_NEAR(c.movement[1], 0.0, 1e-5);
}

TEST(NavCore, TurnInPlaceMovesTheFacingTargetAndKeepsItUnit)
{
  Rig r;
  r.Heading(0.0);
  r.core.Arm(r.t);
  PlannerCommand c;
  for (int i = 0; i < 5; ++i) {c = r.Step(0.0, 0.0, 0.5);}
  EXPECT_EQ(c.mode, M(Mode::kIdle));           // turning in place: IDLE with a moving facing target, never SLOW_WALK
  EXPECT_EQ(c.movement[0], 0.f);
  EXPECT_EQ(c.movement[1], 0.f);
  EXPECT_NEAR(std::hypot(c.facing[0], c.facing[1]), 1.0, 1e-6);
  EXPECT_NEAR(Facing(c), NavParams().yaw_rate_cap * 0.5, 0.06);   // 0.5 rad/s asked, capped: ~0.175 rad after 0.5 s
}

TEST(NavCore, FacingTargetCannotRunAwayFromTheMeasuredHeading)
{
  Rig r;
  r.Heading(0.0);
  r.core.Arm(r.t);
  PlannerCommand c;
  for (int i = 0; i < 100; ++i) {
    r.Heading(0.0);                 // fresh odometry every tick: the robot never actually turns
    c = r.Step(0.0, 0.0, 0.8);
  }
  EXPECT_LE(std::fabs(Facing(c)), NavParams().yaw_lead_max + 0.06);
}

TEST(NavCore, TheYawRateCapLimitsHowFastTheFacingTargetMoves)
{
  Rig r;
  r.Heading(0.0);
  r.core.Arm(r.t);
  PlannerCommand c;
  double body = 0.0;
  for (int i = 0; i < 10; ++i) {
    r.Heading(body);
    c = r.Step(0.0, 0.0, 3.0);      // an absurd yaw command; the body follows the target at once
    body = Facing(c);
  }
  EXPECT_LE(std::fabs(Facing(c)), NavParams().yaw_rate_cap * 1.0 + 0.06);   // <= cap x 1 s
  EXPECT_GT(std::fabs(Facing(c)), 0.5 * NavParams().yaw_rate_cap);          // and it does turn
}

TEST(NavCore, SmallJitterDoesNotChangeTheOutput)
{
  Rig r;
  r.Heading(0.0);
  r.core.Arm(r.t);
  for (int i = 0; i < 12; ++i) {r.Step(0.4, 0.0, 0.0);}
  const auto a = r.Step(0.4, 0.0, 0.0);
  const auto b = r.Step(0.4, 0.02, 0.0);   // ~3 deg of direction jitter, below the 5 deg hysteresis
  EXPECT_EQ(a.movement[0], b.movement[0]);
  EXPECT_EQ(a.movement[1], b.movement[1]);
  EXPECT_EQ(a.speed, b.speed);
  EXPECT_EQ(a.facing[0], b.facing[0]);
}

TEST(NavCore, LargeDirectionChangeIsPassedThrough)
{
  Rig r;
  r.Heading(0.0);
  r.core.Arm(r.t);
  for (int i = 0; i < 12; ++i) {r.Step(0.4, 0.0, 0.0);}
  const auto c = r.Step(0.3, 0.3, 0.0);   // 45 deg left
  EXPECT_NEAR(std::atan2(c.movement[1], c.movement[0]), kPi / 4, 1e-5);
}

TEST(NavCore, RezeroStopsWalkingAndRealignsThePlannerFrame)
{
  Rig r;
  r.Heading(0.0);
  r.core.Arm(r.t);
  for (int i = 0; i < 5; ++i) {r.Step(0.3, 0, 0);}
  r.Heading(1.5);
  r.core.Rezero(r.t);
  EXPECT_EQ(r.Idle().mode, M(Mode::kIdle));   // the old command is dropped
  const auto c = r.Step(0.3, 0, 0);
  EXPECT_NEAR(c.movement[0], 1.0, 1e-5);       // yaw 1.5 is the new zero
  EXPECT_NEAR(c.movement[1], 0.0, 1e-5);
}

TEST(NavCore, CommandFromBeforeArmDoesNotStartTheRobot)
{
  Rig r;
  r.core.OnCmdVel(0.4, 0, 0, 0.0);
  r.t = 0.05;
  r.core.Arm(r.t);
  r.t += 0.05;
  EXPECT_EQ(r.core.Tick(r.t)->mode, M(Mode::kIdle));
}

TEST(NavCore, DisarmStopsOutputAndGivesIdle)
{
  Rig r;
  r.Heading(0.0);
  r.core.Arm(r.t);
  r.Step(0.3, 0, 0);
  r.core.Disarm();
  r.t += kDt;
  EXPECT_FALSE(r.core.Tick(r.t).has_value());
  EXPECT_EQ(r.core.IdleCommand().mode, M(Mode::kIdle));
  EXPECT_EQ(r.core.IdleCommand().speed, -1.f);
}

TEST(NavCore, StaleHeadingFallsBackToTheCommandedTarget)
{
  Rig r;
  r.Heading(0.0);
  r.core.Arm(r.t);
  r.t += 1.0;                       // heading is 1 s old (> odom_timeout 0.5 s)
  r.core.OnCmdVel(0.3, 0, 0, r.t);
  const auto c = r.core.Tick(r.t);
  ASSERT_TRUE(c.has_value());
  EXPECT_EQ(c->mode, M(Mode::kSlowWalk));
  EXPECT_FALSE(r.core.Status(r.t).heading_valid);
}

TEST(NavCore, WrapPi)
{
  EXPECT_NEAR(NavCore::WrapPi(3 * kPi / 2), -kPi / 2, 1e-12);
  EXPECT_NEAR(NavCore::WrapPi(-3 * kPi / 2), kPi / 2, 1e-12);
  EXPECT_NEAR(NavCore::WrapPi(0.3), 0.3, 1e-12);
}
