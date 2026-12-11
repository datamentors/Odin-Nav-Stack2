// Copyright 2026 Datamentors. Licensed under the Apache License, Version 2.0.
// go2_leg_bridge_node: the real leg bridge (Unitree SDK2). MOVES THE ROBOT when enable_motion is true.
#include <memory>

#include "leg_bridge_node.hpp"
#include "sdk_sport_api.hpp"

int main(int argc, char ** argv)
{
  return go2_leg_bridge::RunLegBridge(argc, argv, [](rclcpp::Node & node) {
      auto api = std::make_unique<go2_leg_bridge::SdkSportApi>(
        node.get_parameter("network_interface").as_string(),
        node.get_parameter("sdk_timeout_sec").as_double());
      RCLCPP_INFO(node.get_logger(), "Unitree SDK2 on network interface %s (DDS domain 0)",
        api->network_interface().c_str());
      return api;
    });
}
