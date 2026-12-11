// Copyright 2026 Datamentors. Licensed under the Apache License, Version 2.0.
#include <gtest/gtest.h>

#include <cmath>

#include "level_frame/level_math.hpp"

using level_frame::ForwardYaw;
using level_frame::Quat;
using level_frame::TiltAngle;
using level_frame::YawQuat;

namespace
{
constexpr double kPi = 3.14159265358979323846;

Quat Mul(const Quat & a, const Quat & b)
{
  return Quat{
    a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
    a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
    a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}
Quat AxisAngle(double ax, double ay, double az, double a)
{
  const double s = std::sin(0.5 * a);
  return Quat{ax * s, ay * s, az * s, std::cos(0.5 * a)};
}
// R = Rz(yaw) * Ry(pitch) * Rx(roll)
Quat Rpy(double roll, double pitch, double yaw)
{
  return Mul(Mul(AxisAngle(0, 0, 1, yaw), AxisAngle(0, 1, 0, pitch)), AxisAngle(1, 0, 0, roll));
}
}  // namespace

TEST(LevelMath, PureYawIsKept)
{
  for (double yaw : {-3.0, -1.0, 0.0, 0.7, 2.5}) {
    EXPECT_NEAR(ForwardYaw(YawQuat(yaw)), yaw, 1e-12);
  }
}

TEST(LevelMath, RollAndPitchAreDroppedButTheHeadingStays)
{
  for (double yaw : {-2.0, 0.0, 1.3}) {
    for (double pitch : {-0.2, 0.0, 0.1, 0.3}) {
      for (double roll : {-0.15, 0.0, 0.2}) {
        const Quat q = Rpy(roll, pitch, yaw);
        EXPECT_NEAR(ForwardYaw(q), yaw, 1e-9) << "roll " << roll << " pitch " << pitch << " yaw " << yaw;
      }
    }
  }
}

TEST(LevelMath, LevelQuaternionIsAPureZRotation)
{
  const Quat y = YawQuat(ForwardYaw(Rpy(0.2, -0.3, 1.0)));
  EXPECT_EQ(y.x, 0.0);
  EXPECT_EQ(y.y, 0.0);
  EXPECT_NEAR(y.x * y.x + y.y * y.y + y.z * y.z + y.w * y.w, 1.0, 1e-12);
}

TEST(LevelMath, TiltAngle)
{
  EXPECT_NEAR(TiltAngle(YawQuat(1.0)), 0.0, 1e-9);
  EXPECT_NEAR(TiltAngle(Rpy(0.0, 0.1, 0.5)), 0.1, 1e-9);
  EXPECT_NEAR(TiltAngle(Rpy(0.1, 0.0, -0.5)), 0.1, 1e-9);
  EXPECT_NEAR(TiltAngle(Rpy(0.0, kPi / 2, 0.0)), kPi / 2, 1e-9);
}
