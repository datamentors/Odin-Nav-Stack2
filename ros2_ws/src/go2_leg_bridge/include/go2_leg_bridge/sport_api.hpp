// Copyright 2026 Manifold Tech Ltd. (ROS 1 unitree_control) and Datamentors (ROS 2 port).
// Licensed under the Apache License, Version 2.0.
//
// The few Unitree SDK2 SportClient calls the leg bridge uses, behind an interface so that the
// bridge logic can be tested with a fake (no robot, no SDK). The real implementation is
// SdkSportApi (sdk_sport_api.cpp, built only when unitree_sdk2 is found).
#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace go2_leg_bridge
{

class SportApi
{
public:
  virtual ~SportApi() = default;

  // Connects to the robot (SDK2: ChannelFactory::Init + SportClient::Init). Returns false on failure.
  virtual bool Init() = 0;

  // Same names and return codes as unitree::robot::go2::SportClient (0 = success).
  virtual int32_t StandUp() = 0;
  virtual int32_t BalanceStand() = 0;
  virtual int32_t FreeWalk() = 0;
  virtual int32_t FreeAvoid(bool flag) = 0;
  virtual int32_t ClassicWalk(bool flag) = 0;
  virtual int32_t Move(float vx, float vy, float vyaw) = 0;
  virtual int32_t StopMove() = 0;
  virtual int32_t StandDown() = 0;

  // SportModeState in the ROS 1 layout (19 floats, see leg_bridge_node.cpp). Optional.
  using StateCallback = std::function<void(const std::vector<float> &)>;
  virtual void SetStateCallback(StateCallback /*cb*/) {}
};

}  // namespace go2_leg_bridge
