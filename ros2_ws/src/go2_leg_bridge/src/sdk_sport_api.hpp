// Copyright 2026 Datamentors. Licensed under the Apache License, Version 2.0.
#pragma once

#include <memory>
#include <string>

#include "go2_leg_bridge/sport_api.hpp"

namespace go2_leg_bridge
{

std::string ResolveNetworkInterface(const std::string & requested);

class SdkSportApi : public SportApi
{
public:
  // network_interface: "auto" = ROS 1 rule (UNITREE_NETWORK_INTERFACE, 192.168.123.x, eth0, eth10).
  SdkSportApi(const std::string & network_interface, double timeout_sec);
  ~SdkSportApi() override;

  bool Init() override;
  int32_t StandUp() override;
  int32_t BalanceStand() override;
  int32_t FreeWalk() override;
  int32_t FreeAvoid(bool flag) override;
  int32_t ClassicWalk(bool flag) override;
  int32_t Move(float vx, float vy, float vyaw) override;
  int32_t StopMove() override;
  int32_t StandDown() override;
  void SetStateCallback(StateCallback cb) override;

  const std::string & network_interface() const {return iface_;}

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
  std::string iface_;
  double timeout_sec_;
};

}  // namespace go2_leg_bridge
