// Copyright 2026 Datamentors. Licensed under the Apache License, Version 2.0.
// ROS-free math of the level frame: keep a pose's position and heading, drop its roll and pitch.
#pragma once

#include <algorithm>
#include <cmath>

namespace level_frame
{

struct Quat
{
  double x = 0.0, y = 0.0, z = 0.0, w = 1.0;
};

// Heading of the body +x axis projected on the horizontal plane (not the Euler "yaw" of a ZYX
// decomposition, which degenerates when pitched). Defined for any tilt below 90 degrees.
inline double ForwardYaw(const Quat & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

// Unit quaternion of a pure rotation about +z.
inline Quat YawQuat(double yaw)
{
  return Quat{0.0, 0.0, std::sin(0.5 * yaw), std::cos(0.5 * yaw)};
}

// Angle between the body +z axis and the world +z axis (rad): how far the torso is tilted.
inline double TiltAngle(const Quat & q)
{
  const double r22 = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
  return std::acos(std::clamp(r22, -1.0, 1.0));
}

}  // namespace level_frame
