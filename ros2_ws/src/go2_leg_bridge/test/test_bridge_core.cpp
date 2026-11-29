// Copyright 2026 Datamentors. Licensed under the Apache License, Version 2.0.
// Unit tests of the leg bridge logic with the fake SDK (no ROS, no robot).
#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "go2_leg_bridge/bridge_core.hpp"
#include "go2_leg_bridge/fake_sport_api.hpp"

using go2_leg_bridge::BridgeCore;
using go2_leg_bridge::BridgeParams;
using go2_leg_bridge::FakeSportApi;
using Calls = std::vector<std::string>;

namespace
{
struct Rig
{
  explicit Rig(BridgeParams p = Motion())
  : core(api, p, [this](BridgeCore::Level, const std::string & m) {logs.push_back(m);},
      [this](double s) {slept += s;}) {}
  static BridgeParams Motion()
  {
    BridgeParams p;
    p.enable_motion = true;
    return p;
  }
  FakeSportApi api;
  std::vector<std::string> logs;
  double slept = 0.0;
  BridgeCore core;
};
}  // namespace

TEST(BridgeCore, StartStandsUpLikeRos1)
{
  Rig r;
  ASSERT_TRUE(r.core.Start());
  EXPECT_EQ(r.api.calls(), (Calls{"Init", "StandUp", "BalanceStand", "FreeWalk", "FreeAvoid 0"}));
  EXPECT_DOUBLE_EQ(r.slept, 2.0);  // sleep(1) after StandUp and after BalanceStand
}

TEST(BridgeCore, MotionDisabledNeverMoves)
{
  BridgeParams p;  // enable_motion defaults to false
  Rig r(p);
  ASSERT_TRUE(r.core.Start());
  r.core.OnCmdVel(0.3, 0.0, 0.0, 1.0);
  r.core.Tick(5.0);
  EXPECT_EQ(r.core.ClassicWalk(true), -1);
  r.core.Shutdown();
  EXPECT_EQ(r.api.calls(), (Calls{"Init"}));
}

TEST(BridgeCore, CmdVelBecomesMove)
{
  Rig r;
  r.core.Start();
  r.core.OnCmdVel(0.3, 0.1, -0.2, 10.0);
  EXPECT_EQ(r.api.calls().back(), "Move 0.300 0.100 -0.200");
}

TEST(BridgeCore, LimitsClampEachAxis)
{
  Rig r;
  r.core.Start();
  r.core.OnCmdVel(2.0, -1.0, 3.0, 10.0);
  EXPECT_EQ(r.api.calls().back(), "Move 0.625 -0.625 0.875");
  r.core.OnCmdVel(-0.7, 0.2, -0.9, 10.1);
  EXPECT_EQ(r.api.calls().back(), "Move -0.625 0.200 -0.875");
}

TEST(BridgeCore, NonFiniteCmdVelSendsZero)
{
  Rig r;
  r.core.Start();
  r.core.OnCmdVel(0.3, 0.0, 0.0, 10.0);
  r.core.OnCmdVel(std::nan(""), 0.0, 0.0, 10.1);
  EXPECT_EQ(r.api.calls().back(), "Move 0.000 0.000 0.000");
}

TEST(BridgeCore, StaleCmdVelZeroesOnceAfterTimeout)
{
  Rig r;
  r.core.Start();
  const size_t n0 = r.api.calls().size();
  r.core.OnCmdVel(0.4, 0.0, 0.0, 100.0);
  r.core.Tick(100.45);  // 0.45 s < 0.5 s: nothing
  EXPECT_EQ(r.api.calls().size(), n0 + 1);
  r.core.Tick(100.55);  // 0.55 s > 0.5 s: zero
  EXPECT_EQ(r.api.calls().back(), "Move 0.000 0.000 0.000");
  const size_t n1 = r.api.calls().size();
  r.core.Tick(101.0);   // already zeroed: once only
  r.core.Tick(102.0);
  EXPECT_EQ(r.api.calls().size(), n1);
  r.core.OnCmdVel(0.2, 0.0, 0.0, 103.0);  // fresh command walks again
  EXPECT_EQ(r.api.calls().back(), "Move 0.200 0.000 0.000");
  r.core.Tick(103.6);
  EXPECT_EQ(r.api.calls().back(), "Move 0.000 0.000 0.000");
}

TEST(BridgeCore, NoZeroBeforeFirstCmdOrAfterExplicitZero)
{
  Rig r;
  r.core.Start();
  const size_t n0 = r.api.calls().size();
  r.core.Tick(1000.0);  // never got a cmd_vel: nothing to stop
  r.core.OnCmdVel(0.0, 0.0, 0.0, 1000.0);
  r.core.Tick(1001.0);  // the planner already sent zero
  EXPECT_EQ(r.api.calls().size(), n0 + 1);
}

TEST(BridgeCore, FailedZeroIsRetried)
{
  Rig r;
  r.core.Start();
  r.core.OnCmdVel(0.4, 0.0, 0.0, 0.0);
  r.api.next_ret = 3104;  // SDK RPC timeout code
  r.core.Tick(1.0);
  r.core.Tick(1.05);
  r.api.next_ret = 0;
  r.core.Tick(1.10);
  r.core.Tick(1.15);
  auto c = r.api.calls();
  int zeros = 0;
  for (auto & s : c) {zeros += (s == "Move 0.000 0.000 0.000");}
  EXPECT_EQ(zeros, 3);  // two failed + one that succeeded, then quiet
}

TEST(BridgeCore, ShutdownStopsAndSitsOnce)
{
  Rig r;
  r.core.Start();
  r.core.OnCmdVel(0.3, 0.0, 0.0, 1.0);
  r.core.Shutdown();
  r.core.Shutdown();
  r.core.OnCmdVel(0.3, 0.0, 0.0, 2.0);  // ignored after shutdown
  r.core.Tick(5.0);
  auto c = r.api.calls();
  ASSERT_GE(c.size(), 2u);
  EXPECT_EQ(c[c.size() - 2], "StopMove");
  EXPECT_EQ(c.back(), "StandDown");
  EXPECT_EQ(c.size(), 8u);  // Init StandUp BalanceStand FreeWalk FreeAvoid Move StopMove StandDown
}

TEST(BridgeCore, SitOnStopCanBeDisabled)
{
  auto p = Rig::Motion();
  p.sit_on_stop = false;
  Rig r(p);
  r.core.Start();
  r.core.Shutdown();
  EXPECT_EQ(r.api.calls().back(), "StopMove");
}

TEST(BridgeCore, InitFailureMeansNoMotion)
{
  BridgeParams p = Rig::Motion();
  FakeSportApi api("", /*init_ok=*/false);
  BridgeCore core(api, p, [](BridgeCore::Level, const std::string &) {}, [](double) {});
  EXPECT_FALSE(core.Start());
  core.OnCmdVel(0.3, 0.0, 0.0, 1.0);
  core.Shutdown();
  EXPECT_EQ(api.calls(), (Calls{"Init"}));
}

TEST(BridgeCore, ClassicWalkPassesThrough)
{
  Rig r;
  r.core.Start();
  EXPECT_EQ(r.core.ClassicWalk(true), 0);
  EXPECT_EQ(r.api.calls().back(), "ClassicWalk 1");
}
