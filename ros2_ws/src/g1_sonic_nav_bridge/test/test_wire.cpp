// Copyright 2026 Datamentors. Licensed under the Apache License, Version 2.0.
// Golden-bytes test of the SONIC wire frames. The expected payloads were produced by SONIC's own sender
// (gear_sonic/utils/teleop/zmq/zmq_planner_sender.py: build_planner_message / build_command_message, fork
// datamentors/GR00T-WholeBodyControl a2d58a2) for the inputs named in each test. Frame lengths: planner
// 1323 = 7 + 1280 + 36, command 1290 = 7 + 1280 + 3. SONIC drops anything shorter than the header.
#include <gtest/gtest.h>

#include <cstdio>
#include <string>

#include "g1_sonic_nav_bridge/wire.hpp"

using g1_sonic_nav::BuildCommandFrame;
using g1_sonic_nav::BuildPlannerFrame;
using g1_sonic_nav::kHeaderSize;
using g1_sonic_nav::PlannerCommand;

namespace
{
const char kPlannerHeader[] =
  "{\"v\":1,\"endian\":\"le\",\"count\":1,\"fields\":[{\"name\":\"mode\",\"dtype\":\"i32\",\"shape\":[1]},"
  "{\"name\":\"movement\",\"dtype\":\"f32\",\"shape\":[3]},{\"name\":\"facing\",\"dtype\":\"f32\",\"shape\":[3]},"
  "{\"name\":\"speed\",\"dtype\":\"f32\",\"shape\":[1]},{\"name\":\"height\",\"dtype\":\"f32\",\"shape\":[1]}]}";
const char kCommandHeader[] =
  "{\"v\":1,\"endian\":\"le\",\"count\":1,\"fields\":[{\"name\":\"start\",\"dtype\":\"u8\",\"shape\":[1]},"
  "{\"name\":\"stop\",\"dtype\":\"u8\",\"shape\":[1]},{\"name\":\"planner\",\"dtype\":\"u8\",\"shape\":[1]}]}";

std::string Hex(const std::vector<uint8_t> & b, std::size_t from)
{
  std::string s;
  char t[3];
  for (std::size_t i = from; i < b.size(); ++i) {
    std::snprintf(t, sizeof t, "%02x", b[i]);
    s += t;
  }
  return s;
}

// topic + NUL-padded header must be byte-identical to the reference sender's.
void ExpectFraming(const std::vector<uint8_t> & f, const std::string & topic, const char * header)
{
  ASSERT_GE(f.size(), topic.size() + kHeaderSize);
  EXPECT_EQ(std::string(f.begin(), f.begin() + topic.size()), topic);
  const std::string h(f.begin() + topic.size(), f.begin() + topic.size() + kHeaderSize);
  const std::string text(header);
  EXPECT_EQ(h.substr(0, text.size()), text);
  for (std::size_t i = text.size(); i < h.size(); ++i) {ASSERT_EQ(h[i], '\0') << "padding at " << i;}
}
}  // namespace

TEST(Wire, PlannerWalkForward)
{
  // build_planner_message(1, [1,0,0], [1,0,0], 0.3, -1.0)
  PlannerCommand c;
  c.mode = 1;
  c.movement[0] = 1;
  c.facing[0] = 1;
  c.speed = 0.3f;
  const auto f = BuildPlannerFrame(c);
  ASSERT_EQ(f.size(), 1323u);
  ExpectFraming(f, "planner", kPlannerHeader);
  EXPECT_EQ(Hex(f, 7 + kHeaderSize),
    "01000000" "0000803f0000000000000000" "0000803f0000000000000000" "9a99993e" "000080bf");
}

TEST(Wire, PlannerIdleFacingLeft)
{
  // build_planner_message(0, [0,0,0], [0,1,0], -1.0, -1.0)
  PlannerCommand c;
  c.facing[0] = 0;
  c.facing[1] = 1;
  const auto f = BuildPlannerFrame(c);
  ASSERT_EQ(f.size(), 1323u);
  ExpectFraming(f, "planner", kPlannerHeader);
  EXPECT_EQ(Hex(f, 7 + kHeaderSize),
    "00000000" "000000000000000000000000" "00000000" "0000803f" "00000000" "000080bf" "000080bf");
}

TEST(Wire, PlannerDiagonal)
{
  // build_planner_message(1, [0.6,-0.8,0], [0.0,-1.0,0], 0.25, -1.0)
  PlannerCommand c;
  c.mode = 1;
  c.movement[0] = 0.6f;
  c.movement[1] = -0.8f;
  c.facing[0] = 0.0f;
  c.facing[1] = -1.0f;
  c.speed = 0.25f;
  const auto f = BuildPlannerFrame(c);
  ASSERT_EQ(f.size(), 1323u);
  EXPECT_EQ(Hex(f, 7 + kHeaderSize),
    "01000000" "9a99193f" "cdcc4cbf" "00000000" "00000000" "000080bf" "00000000" "0000803e" "000080bf");
}

TEST(Wire, CommandStartPlanner)
{
  // build_command_message(True, False, True)
  const auto f = BuildCommandFrame(true, false, true);
  ASSERT_EQ(f.size(), 1290u);
  ExpectFraming(f, "command", kCommandHeader);
  EXPECT_EQ(Hex(f, 7 + kHeaderSize), "010001");
}

TEST(Wire, CommandStop)
{
  // build_command_message(False, True, False)
  const auto f = BuildCommandFrame(false, true, false);
  ASSERT_EQ(f.size(), 1290u);
  EXPECT_EQ(Hex(f, 7 + kHeaderSize), "000100");
}
