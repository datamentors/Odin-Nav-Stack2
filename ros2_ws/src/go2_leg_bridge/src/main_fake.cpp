// Copyright 2026 Datamentors. Licensed under the Apache License, Version 2.0.
// go2_leg_bridge_fake: same node, fake SDK (moves nothing). Every SportClient call is written to the
// file in the fake_call_log parameter, one line "<steady seconds> <call>". For tests and dry runs.
#include <memory>

#include "go2_leg_bridge/fake_sport_api.hpp"
#include "leg_bridge_node.hpp"

int main(int argc, char ** argv)
{
  return go2_leg_bridge::RunLegBridge(argc, argv, [](rclcpp::Node & node) {
      const auto path = node.get_parameter("fake_call_log").as_string();
      RCLCPP_WARN(node.get_logger(), "FAKE Unitree SDK: nothing moves. Calls -> %s",
        path.empty() ? "(memory only)" : path.c_str());
      return std::make_unique<go2_leg_bridge::FakeSportApi>(path);
    });
}
