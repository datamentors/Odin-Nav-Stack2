// Copyright 2026 Datamentors. Licensed under the Apache License, Version 2.0.
#include "g1_sonic_nav_bridge/nav_core.hpp"

#include <algorithm>
#include <cmath>

namespace g1_sonic_nav
{

namespace
{
constexpr double kPi = 3.14159265358979323846;

double Finite(double v) {return std::isfinite(v) ? v : 0.0;}

double AngDiff(double a, double b) {return std::fabs(NavCore::WrapPi(a - b));}

double DirAngle(const float m[3]) {return std::atan2(static_cast<double>(m[1]), static_cast<double>(m[0]));}
}  // namespace

double NavCore::WrapPi(double a)
{
  a = std::fmod(a + kPi, 2.0 * kPi);
  if (a < 0) {a += 2.0 * kPi;}
  return a - kPi;
}

NavCore::NavCore(const NavParams & params)
: p_(params) {}

bool NavCore::armed() const
{
  std::lock_guard<std::mutex> lk(mtx_);
  return armed_;
}

void NavCore::OnCmdVel(double vx, double vy, double wz, double now)
{
  std::lock_guard<std::mutex> lk(mtx_);
  vx_ = Finite(vx);
  vy_ = Finite(vy);
  wz_ = Finite(wz);
  cmd_t_ = now;
  have_cmd_ = true;
}

void NavCore::OnHeading(double yaw, double now)
{
  if (!std::isfinite(yaw)) {return;}
  std::lock_guard<std::mutex> lk(mtx_);
  odom_yaw_ = yaw;
  odom_t_ = now;
  have_odom_ = true;
  if (armed_ && !zero_valid_) {  // armed before the first heading: it defines the planner zero
    zero_yaw_ = yaw;
    zero_valid_ = true;
  }
}

bool NavCore::HeadingValid(double now) const
{
  return zero_valid_ && have_odom_ && (now - odom_t_) <= p_.odom_timeout;
}

void NavCore::ResetMotionLocked()
{
  walking_ = false;
  cur_speed_ = 0.0;
  have_cmd_ = false;  // a command from before the (re)arm must not start the robot
  last_sent_.reset();
  target_yaw_ = 0.0;
}

void NavCore::Arm(double now)
{
  std::lock_guard<std::mutex> lk(mtx_);
  armed_ = true;
  ResetMotionLocked();
  zero_valid_ = have_odom_ && (now - odom_t_) <= p_.odom_timeout;
  if (zero_valid_) {zero_yaw_ = odom_yaw_;}
  last_tick_t_ = now;
  have_tick_ = true;
}

void NavCore::Rezero(double now)
{
  std::lock_guard<std::mutex> lk(mtx_);
  if (!armed_) {return;}
  ResetMotionLocked();
  zero_valid_ = have_odom_ && (now - odom_t_) <= p_.odom_timeout;
  if (zero_valid_) {zero_yaw_ = odom_yaw_;}
}

void NavCore::Disarm()
{
  std::lock_guard<std::mutex> lk(mtx_);
  armed_ = false;
  walking_ = false;
  cur_speed_ = 0.0;
  have_cmd_ = false;
  last_sent_.reset();
}

PlannerCommand NavCore::IdleLocked() const
{
  PlannerCommand c;
  c.mode = static_cast<int32_t>(Mode::kIdle);
  c.facing[0] = static_cast<float>(std::cos(target_yaw_));
  c.facing[1] = static_cast<float>(std::sin(target_yaw_));
  c.facing[2] = 0.f;
  return c;
}

PlannerCommand NavCore::IdleCommand() const
{
  std::lock_guard<std::mutex> lk(mtx_);
  return IdleLocked();
}

std::optional<PlannerCommand> NavCore::Tick(double now)
{
  std::lock_guard<std::mutex> lk(mtx_);
  if (!armed_) {return std::nullopt;}

  double dt = have_tick_ ? now - last_tick_t_ : 0.1;
  dt = std::clamp(dt, 0.0, 0.5);
  last_tick_t_ = now;
  have_tick_ = true;

  const bool fresh = have_cmd_ && (now - cmd_t_) <= p_.stale_timeout;
  const bool hv = HeadingValid(now);
  const double h = hv ? WrapPi(odom_yaw_ - zero_yaw_) : target_yaw_;

  double vx = fresh ? vx_ : 0.0;
  double vy = fresh ? vy_ : 0.0;
  double wz = fresh ? wz_ : 0.0;

  // --- heading target
  if (!fresh) {
    if (hv) {target_yaw_ = h;}  // do not turn to an old target after a stall
  } else {
    wz = std::clamp(wz, -p_.yaw_rate_cap, p_.yaw_rate_cap);
    if (std::fabs(wz) < p_.turn_deadband) {wz = 0.0;}
    target_yaw_ = WrapPi(target_yaw_ + wz * dt);
    if (hv) {
      const double d = std::clamp(WrapPi(target_yaw_ - h), -p_.yaw_lead_max, p_.yaw_lead_max);
      target_yaw_ = WrapPi(h + d);
    }
  }

  // --- translation
  vy = std::clamp(vy, -p_.lateral_cap, p_.lateral_cap);
  vx = std::clamp(vx, -p_.speed_cap, p_.speed_cap);
  const double v = std::hypot(vx, vy);
  if (!walking_ && v >= p_.speed_floor) {
    walking_ = true;
  } else if (walking_ && v < p_.speed_floor * p_.walk_exit_ratio) {
    walking_ = false;
  }

  PlannerCommand c = IdleLocked();
  if (walking_) {
    const double want = std::clamp(v, p_.speed_floor, p_.speed_cap);
    if (cur_speed_ < p_.speed_floor) {
      cur_speed_ = p_.speed_floor;  // cannot walk slower than the floor: start at it
    } else if (want > cur_speed_) {
      cur_speed_ = std::min(want, cur_speed_ + p_.max_accel * dt);
    } else {
      cur_speed_ = std::max(want, cur_speed_ - p_.max_accel * dt);
    }
    if (v > 1e-6) {
      // body direction -> planner frame by the measured heading (target if no heading yet)
      const double bx = vx / v, by = vy / v;
      const double wx = bx * std::cos(h) - by * std::sin(h);
      const double wy = bx * std::sin(h) + by * std::cos(h);
      last_dir_ = std::atan2(wy, wx);
    }
    c.mode = static_cast<int32_t>(Mode::kSlowWalk);
    c.movement[0] = static_cast<float>(std::cos(last_dir_));
    c.movement[1] = static_cast<float>(std::sin(last_dir_));
    c.speed = static_cast<float>(cur_speed_);
  } else {
    cur_speed_ = 0.0;
    if (fresh && p_.turn_in_place && wz != 0.0) {
      c.mode = static_cast<int32_t>(p_.turn_mode);  // zero movement: turn toward `facing`
    }
  }

  // --- hold outputs that moved less than the hysteresis (SONIC replans on every change)
  if (last_sent_) {
    const PlannerCommand & l = *last_sent_;
    if (AngDiff(std::atan2(c.facing[1], c.facing[0]), std::atan2(l.facing[1], l.facing[0])) <
      p_.facing_hysteresis)
    {
      c.facing[0] = l.facing[0];
      c.facing[1] = l.facing[1];
    }
    if (c.mode == l.mode && c.mode == static_cast<int32_t>(Mode::kSlowWalk) && walking_) {
      if (AngDiff(DirAngle(c.movement), DirAngle(l.movement)) < p_.direction_hysteresis) {
        c.movement[0] = l.movement[0];
        c.movement[1] = l.movement[1];
      }
      if (std::fabs(static_cast<double>(c.speed) - l.speed) < p_.speed_hysteresis) {
        c.speed = l.speed;
      }
    }
  }
  last_sent_ = c;
  return c;
}

NavStatus NavCore::Status(double now) const
{
  std::lock_guard<std::mutex> lk(mtx_);
  NavStatus s;
  s.armed = armed_;
  s.walking = walking_;
  s.cmd_fresh = have_cmd_ && (now - cmd_t_) <= p_.stale_timeout;
  s.heading_valid = HeadingValid(now);
  s.heading = s.heading_valid ? WrapPi(odom_yaw_ - zero_yaw_) : 0.0;
  s.target_yaw = target_yaw_;
  if (last_sent_) {
    s.mode = last_sent_->mode;
    s.speed = last_sent_->speed > 0 ? last_sent_->speed : 0.0;
  }
  return s;
}

}  // namespace g1_sonic_nav
