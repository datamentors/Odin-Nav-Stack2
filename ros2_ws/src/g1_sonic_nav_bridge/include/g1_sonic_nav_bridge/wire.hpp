// Copyright 2026 Datamentors. Licensed under the Apache License, Version 2.0.
//
// SONIC (GR00T-WholeBodyControl, gear_sonic_deploy zmq_manager) ZMQ wire format, ROS-free.
//   frame   = topic bytes + 1280-byte NUL-padded JSON header + packed little-endian fields
//   header  = {"v":1,"endian":"le","count":1,"fields":[{"name":..,"dtype":..,"shape":[..]},..]}
// Reference: gear_sonic/utils/teleop/zmq/zmq_planner_sender.py (build_planner_message,
// build_command_message). The golden-bytes test in test/test_wire.cpp pins these frames to that sender.
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace g1_sonic_nav
{

constexpr std::size_t kHeaderSize = 1280;

// SONIC LocomotionMode values used here. Only IDLE and SLOW_WALK are ever sent (see NavCore).
enum class Mode : int32_t
{
  kIdle = 0,
  kSlowWalk = 1,
};

// Body of a SONIC `planner` message (only the five fields this bridge sends; never the vr_* fields,
// which enable VR upper-body control).
struct PlannerCommand
{
  int32_t mode = static_cast<int32_t>(Mode::kIdle);
  float movement[3] = {0.f, 0.f, 0.f};  // unit direction in the planner frame (0 = no translation)
  float facing[3] = {1.f, 0.f, 0.f};    // unit heading target in the planner frame; never all-zero
  float speed = -1.f;                   // m/s; -1 = SONIC default for the mode
  float height = -1.f;                  // m; -1 = default
};

// `planner` topic frame (topic + header + 36-byte payload).
std::vector<uint8_t> BuildPlannerFrame(const PlannerCommand & cmd);

// `command` topic frame (start/stop/planner flags). The bridge NEVER sends this: exactly one process
// (the demo's motion server) owns `command`, because every command message overwrites SONIC's planner
// flag. It exists for the golden test and for a later ardia-mode adapter.
std::vector<uint8_t> BuildCommandFrame(bool start, bool stop, bool planner);

}  // namespace g1_sonic_nav
