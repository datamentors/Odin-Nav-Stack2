// Copyright 2026 Datamentors. Licensed under the Apache License, Version 2.0.
#include "go2_leg_bridge/bridge_core.hpp"

#include <cmath>
#include <cstdio>
#include <string>

namespace go2_leg_bridge
{

namespace
{
std::string Fmt(const char * fmt, double a, double b, double c)
{
  char buf[160];
  std::snprintf(buf, sizeof(buf), fmt, a, b, c);
  return buf;
}
}  // namespace

BridgeCore::BridgeCore(SportApi & api, const BridgeParams & params, Logger log, Sleeper sleep)
: api_(api), p_(params), log_(std::move(log)), sleep_(std::move(sleep))
{
}

double BridgeCore::Clamp(double v, double limit)
{
  if (!(limit > 0.0)) {
    return v;  // limit <= 0 or NaN: no clamp
  }
  return v > limit ? limit : (v < -limit ? -limit : v);
}

bool BridgeCore::Start()
{
  std::lock_guard<std::mutex> lk(mtx_);
  if (started_ || shut_down_) {
    return started_;
  }
  if (!api_.Init()) {
    log_(Level::kError, "Unitree SDK2 init failed: legs not connected");
    return false;
  }
  started_ = true;
  if (!p_.enable_motion) {
    log_(Level::kWarn,
      "enable_motion is false: connected, but the bridge will NOT stand up, move or sit down "
      "(ROS 1 equivalent: started without --with-bridge)");
    return true;
  }
  // Same order as ROS 1 unitree_vel_controller.cpp (Custom::Custom).
  if (p_.stand_on_start) {
    int32_t r = api_.StandUp();
    if (r != 0) {log_(Level::kWarn, "StandUp returned " + std::to_string(r));}
    sleep_(p_.settle_sec);
    r = api_.BalanceStand();
    if (r != 0) {log_(Level::kWarn, "BalanceStand returned " + std::to_string(r));}
    sleep_(p_.settle_sec);
  }
  standing_ = true;
  if (p_.free_walk) {
    int32_t r = api_.FreeWalk();
    log_(r == 0 ? Level::kInfo : Level::kError,
      r == 0 ? "Switched to AI Walk mode (FreeWalk)." :
      "Failed to switch to AI Walk mode (FreeWalk returned " + std::to_string(r) + ")");
  }
  int32_t r = api_.FreeAvoid(p_.free_avoid);
  log_(r == 0 ? Level::kInfo : Level::kError,
    std::string(p_.free_avoid ? "Enabled" : "Disabled") + " Unitree obstacle avoidance (FreeAvoid " +
    (r == 0 ? "ok)" : "returned " + std::to_string(r) + ")"));
  log_(Level::kInfo, Fmt("legs ready: limits |vx|,|vy| <= %.3f m/s, |vyaw| <= %.3f rad/s, "
    "cmd_vel timeout %.2f s", p_.max_linear_vel, p_.max_angular_vel, p_.cmd_vel_timeout));
  return true;
}

void BridgeCore::OnCmdVel(double vx, double vy, double vyaw, double now)
{
  std::lock_guard<std::mutex> lk(mtx_);
  if (!started_ || shut_down_) {
    return;
  }
  have_cmd_ = true;
  last_cmd_t_ = now;
  if (!p_.enable_motion) {
    return;
  }
  if (!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(vyaw)) {
    log_(Level::kError, Fmt("non-finite /cmd_vel (%.3f, %.3f, %.3f) -> zero", vx, vy, vyaw));
    SendZero("non-finite cmd_vel");
    return;
  }
  const double cx = Clamp(vx, p_.max_linear_vel);
  const double cy = Clamp(vy, p_.max_linear_vel);
  const double cw = Clamp(vyaw, p_.max_angular_vel);
  const int32_t ret = api_.Move(static_cast<float>(cx), static_cast<float>(cy), static_cast<float>(cw));
  if (ret != 0) {
    // ROS 1: ROS_WARN_THROTTLE(1.0, "Move failed ...") on every failure.
    if (move_fail_count_++ % 20 == 0) {
      log_(Level::kWarn, Fmt("Move failed: cmd=(%.3f, %.3f, %.3f)", cx, cy, cw) + " ret=" +
        std::to_string(ret));
    }
    zeroed_ = false;  // unknown state: the stale check will send a zero later
    return;
  }
  zeroed_ = (cx == 0.0 && cy == 0.0 && cw == 0.0);
}

void BridgeCore::Tick(double now)
{
  std::lock_guard<std::mutex> lk(mtx_);
  if (!started_ || shut_down_ || !p_.enable_motion || !have_cmd_ || zeroed_) {
    return;
  }
  const double age = now - last_cmd_t_;
  if (age > p_.cmd_vel_timeout) {
    char buf[120];
    std::snprintf(buf, sizeof(buf), "/cmd_vel stale for %.2f s (timeout %.2f s) -> Move(0, 0, 0)",
      age, p_.cmd_vel_timeout);
    log_(Level::kWarn, buf);
    SendZero("cmd_vel stale");
  }
}

void BridgeCore::SendZero(const char * why)
{
  const int32_t ret = api_.Move(0.0f, 0.0f, 0.0f);
  if (ret == 0) {
    zeroed_ = true;
  } else {
    zeroed_ = false;  // retried on the next Tick
    log_(Level::kError, std::string("zero Move failed (") + why + "), ret=" + std::to_string(ret));
  }
}

void BridgeCore::Shutdown()
{
  std::lock_guard<std::mutex> lk(mtx_);
  if (shut_down_) {
    return;
  }
  shut_down_ = true;
  if (!started_ || !p_.enable_motion) {
    log_(Level::kInfo, "shutdown: motion was not enabled, nothing to stop");
    return;
  }
  log_(Level::kWarn, "Initiating safe shutdown: StopMove" +
    std::string(p_.sit_on_stop && standing_ ? " + StandDown" : ""));
  int32_t r = api_.StopMove();
  if (r != 0) {log_(Level::kError, "StopMove returned " + std::to_string(r));}
  if (p_.sit_on_stop && standing_) {
    r = api_.StandDown();
    if (r != 0) {log_(Level::kError, "StandDown returned " + std::to_string(r));}
    standing_ = false;
  }
  log_(Level::kInfo, "Safety procedures completed.");
}

int32_t BridgeCore::ClassicWalk(bool flag)
{
  std::lock_guard<std::mutex> lk(mtx_);
  if (!started_ || shut_down_ || !p_.enable_motion) {
    return -1;
  }
  return api_.ClassicWalk(flag);
}

}  // namespace go2_leg_bridge
