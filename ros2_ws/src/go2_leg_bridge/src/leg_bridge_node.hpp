// Copyright 2026 Datamentors. Licensed under the Apache License, Version 2.0.
#pragma once

#include <functional>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "go2_leg_bridge/sport_api.hpp"

namespace go2_leg_bridge
{

// Builds the SportApi once the node exists (the factory may read node parameters).
using ApiFactory = std::function<std::unique_ptr<SportApi>(rclcpp::Node &)>;

// Runs the node "vel_to_sdk" (ROS 1 name kept) until SIGINT/SIGTERM, then StopMove + StandDown.
int RunLegBridge(int argc, char ** argv, const ApiFactory & factory);

}  // namespace go2_leg_bridge
