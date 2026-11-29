// Copyright 2026 Datamentors. Licensed under the Apache License, Version 2.0.
//
// ROS-free logic of the Go2 leg bridge: start-up sequence, /cmd_vel -> Move with limits,
// stale /cmd_vel -> zero, shutdown -> StopMove + StandDown. Time is passed in (seconds, any
// monotonic clock) so the unit tests can drive it.
#pragma once

#include <functional>
#include <mutex>
#include <string>

#include "go2_leg_bridge/sport_api.hpp"

namespace go2_leg_bridge
{

struct BridgeParams
{
  // Explicit opt-in to move the legs (ROS 1: ons2_start.sh --with-bridge). When false the bridge
  // connects (and publishes the sport state) but never stands up, moves or sits down.
  bool enable_motion = false;
  bool stand_on_start = true;   // StandUp, BalanceStand at start (ROS 1: always)
  bool free_walk = true;        // FreeWalk ("AI walk") after standing (ROS 1: always)
  bool free_avoid = false;      // FreeAvoid(false): Unitree obstacle avoidance off (ROS 1: always)
  bool sit_on_stop = true;      // StandDown after StopMove on clean stop (ROS 1: always)
  double settle_sec = 1.0;      // pause after StandUp and after BalanceStand (ROS 1: sleep(1))
  // Limits (robots/go2/robot.yaml bridge.common; = NeuPAN max_speed [0.625, 0.875]).
  // ROS 1 unitree_control did not clamp; these are new.
  double max_linear_vel = 0.625;   // m/s, applied to |vx| and |vy| separately
  double max_angular_vel = 0.875;  // rad/s, |vyaw|
  // /cmd_vel older than this -> Move(0,0,0) (robots/go2/robot.yaml bridge.common.cmd_vel_timeout).
  // ROS 1 unitree_control had no timeout; this is new.
  double cmd_vel_timeout = 0.5;
};

class BridgeCore
{
public:
  enum class Level { kInfo, kWarn, kError };
  using Logger = std::function<void(Level, const std::string &)>;
  using Sleeper = std::function<void(double)>;

  BridgeCore(SportApi & api, const BridgeParams & params, Logger log, Sleeper sleep);

  // Connect, then (if enable_motion) stand up. Returns false if the SDK could not connect.
  bool Start();
  // A /cmd_vel message received at time now.
  void OnCmdVel(double vx, double vy, double vyaw, double now);
  // Called periodically (the node uses 20 Hz): zero the legs when /cmd_vel went stale.
  void Tick(double now);
  // StopMove + StandDown, once. Safe to call more than once (destructor, signal, end of main).
  void Shutdown();
  // /unitree/classic_walk_mode service. Returns the SDK code.
  int32_t ClassicWalk(bool flag);

  bool started() const { return started_; }
  bool standing() const { return standing_; }
  bool shut_down() const { return shut_down_; }
  const BridgeParams & params() const { return p_; }

  static double Clamp(double v, double limit);

private:
  void SendZero(const char * why);

  SportApi & api_;
  BridgeParams p_;
  Logger log_;
  Sleeper sleep_;
  std::mutex mtx_;
  bool started_ = false;
  bool standing_ = false;
  bool shut_down_ = false;
  bool have_cmd_ = false;
  bool zeroed_ = true;  // the last thing sent to the legs is a zero (or nothing yet)
  double last_cmd_t_ = 0.0;
  int move_fail_count_ = 0;
};

}  // namespace go2_leg_bridge
