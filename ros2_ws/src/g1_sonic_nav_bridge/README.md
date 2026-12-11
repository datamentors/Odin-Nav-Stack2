# g1_sonic_nav_bridge

Unitree G1 navigation bridge for ROS 2 (Humble): `/cmd_vel` (+ odometry yaw) → SONIC `planner` frames (ZMQ).
Design and decisions: `docs/usage/G1_ODIN_INTEGRATION_PLAN.md` (D3/D4).

- `wire` — SONIC ZMQ frame builders (topic + 1280-byte JSON header + packed fields). Pinned byte-for-byte to
  SONIC's `zmq_planner_sender.py` by `test/test_wire.cpp`.
- `NavCore` — ROS-free logic: arm/disarm, SLOW_WALK only (floor 0.2 m/s), body→planner frame by the measured
  heading, heading target with a lead limit, stale `/cmd_vel` → explicit IDLE, output hysteresis (SONIC replans on
  every change).
- `g1_sonic_nav_bridge` node — thin wrapper. Starts **disarmed**; sends **nothing** unless `enable_output:=true`;
  never sends SONIC `start`/`stop`/`command` (the demo's motion server is the single `command` owner).

```bash
ros2 launch g1_sonic_nav_bridge g1_sonic_nav_bridge.launch.py          # nothing leaves the process
ros2 service call /g1_sonic_nav_bridge/arm std_srvs/srv/Trigger        # after the planner (re)initialised
ros2 service call /g1_sonic_nav_bridge/disarm std_srvs/srv/Trigger     # sends one IDLE
ros2 service call /g1_sonic_nav_bridge/rezero std_srvs/srv/Trigger     # planner re-initialised while armed
```

Sinks: `none` (default), `zmq_push` (connect, demo: relay into the motion server), `zmq_pub` (bind, sim).

Tests: `colcon test --packages-select g1_sonic_nav_bridge` (gtests, no ROS graph needed) and
`python3 test/e2e_node_zmq.py` (node ↔ ZMQ SUB parsing frames like SONIC; needs `python3-zmq`).
