// Copyright 2026 Datamentors. Licensed under the Apache License, Version 2.0.
//
// ROS-free core of the G1 navigation bridge: /cmd_vel (body frame) -> SONIC planner commands.
// Time is passed in (seconds, any monotonic clock) so the unit tests can drive it.
//
// Semantics (docs/usage/G1_ODIN_INTEGRATION_PLAN.md, D4):
//  * Nothing is produced until Arm(); Disarm() ends with one IDLE command. Arm/disarm is walking vs
//    IDLE only: SONIC start/stop (process lifecycle) belongs to the demo's Controller, never to nav.
//  * Only IDLE and SLOW_WALK are used. SLOW_WALK cannot go below ~0.2 m/s, so a speed under the floor is
//    IDLE (with hysteresis); speeds are capped, and accelerated by a limit.
//  * `facing` is an absolute yaw target in the planner frame: facing = (cos psi, sin psi, 0), never zero.
//    The body-frame cmd_vel direction is rotated into the planner frame by the MEASURED heading
//    (odometry yaw minus yaw at the last planner (re)initialisation), not by the commanded target.
//    psi integrates the commanded yaw rate and is kept within `yaw_lead_max` of the measured heading.
//  * A cmd_vel older than `stale_timeout` yields an explicit IDLE command (SONIC's own 1 s auto-IDLE is a
//    backstop only).
//  * Turning in place is an IDLE command whose `facing` target moves (SONIC turns toward `facing` when the movement
//    vector is zero, as the gamepad/keyboard "turn in place" does); SLOW_WALK with a zero vector is never sent.
//  * Outputs are held (not changed) while they move less than the hysteresis thresholds, because SONIC
//    replans on every change of direction, speed, facing or mode.
#pragma once

#include <mutex>
#include <optional>

#include "g1_sonic_nav_bridge/wire.hpp"

namespace g1_sonic_nav
{

struct NavParams
{
  double speed_floor = 0.20;       // m/s: SLOW_WALK's documented minimum
  double speed_cap = 0.40;         // m/s: cap on the commanded speed
  double lateral_cap = 0.30;       // m/s: cap on |vy| before combining with vx
  double yaw_rate_cap = 0.35;      // rad/s: cap on |wz| used to move the heading target (SONIC turns slowly: with 0.8 the
                                   // target ran ahead of the body and the heading weaved by +-0.8 rad)
  double turn_deadband = 0.08;     // rad/s: |wz| below this is ignored
  double max_accel = 0.50;         // m/s^2: speed change limit while walking
  double walk_exit_ratio = 0.60;   // stop walking when speed < floor * ratio (start needs >= floor)
  double stale_timeout = 0.25;     // s without cmd_vel -> IDLE
  double odom_timeout = 0.50;      // s without a heading -> fall back to the commanded target
  double yaw_lead_max = 0.25;      // rad: max |target - measured heading|
  double direction_hysteresis = 0.0873;  // rad (5 deg)
  double facing_hysteresis = 0.0524;     // rad (3 deg)
  double speed_hysteresis = 0.05;        // m/s
};

struct NavStatus
{
  bool armed = false;
  bool walking = false;
  bool cmd_fresh = false;
  bool heading_valid = false;
  int32_t mode = 0;
  double speed = 0.0;     // commanded speed of the last command (0 when none)
  double heading = 0.0;   // measured heading in the planner frame (rad), if heading_valid
  double target_yaw = 0.0;
};

class NavCore
{
public:
  explicit NavCore(const NavParams & params = NavParams());

  // A /cmd_vel message (body frame: x forward, y left, z yaw rate) received at time now.
  // Non-finite values are treated as zero.
  void OnCmdVel(double vx, double vy, double wz, double now);
  // Odometry yaw (rad, about +z, in the odometry frame) received at time now.
  void OnHeading(double yaw, double now);

  // Start producing commands. Call right after the planner (re)initialised: that instant defines the
  // planner frame's zero (psi = 0 = the current odometry yaw).
  void Arm(double now);
  // The planner re-initialised while armed (e.g. STREAMED -> PLANNER): re-zero and stop walking.
  void Rezero(double now);
  // Stop producing commands. The caller sends IdleCommand() once.
  void Disarm();

  // The command to send at time now (called at the output rate), or nullopt when disarmed.
  std::optional<PlannerCommand> Tick(double now);
  // IDLE, no translation, current facing target.
  PlannerCommand IdleCommand() const;

  NavStatus Status(double now) const;
  bool armed() const;
  const NavParams & params() const {return p_;}

  static double WrapPi(double a);

private:
  bool HeadingValid(double now) const;       // requires mtx_
  PlannerCommand IdleLocked() const;          // requires mtx_
  void ResetMotionLocked();                   // requires mtx_

  NavParams p_;
  mutable std::mutex mtx_;
  bool armed_ = false;

  // inputs
  bool have_cmd_ = false;
  double vx_ = 0, vy_ = 0, wz_ = 0, cmd_t_ = 0;
  bool have_odom_ = false;
  double odom_yaw_ = 0, odom_t_ = 0;
  // planner-frame alignment
  bool zero_valid_ = false;
  double zero_yaw_ = 0;
  // state
  double target_yaw_ = 0;
  bool walking_ = false;
  double cur_speed_ = 0;
  double last_dir_ = 0;     // planner-frame direction of the last walking command
  double last_tick_t_ = 0;
  bool have_tick_ = false;
  std::optional<PlannerCommand> last_sent_;
};

}  // namespace g1_sonic_nav
