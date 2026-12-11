#!/usr/bin/env python3
"""Check that the level frame (yaw-only) stays level while the sensor frame sways.

Samples TF for a few seconds and requires, for every sample:
  * odom -> <level>: roll = pitch = 0 (pure z rotation), position and heading equal to odin1_base_link's;
  * with --expect-tilt D (degrees > 0): odin1_base_link really is tilted somewhere (the mock sways it),
    otherwise the check would pass vacuously.
"""
import argparse
import math
import sys
import time

import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener


def rpy(q):
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return roll, pitch, yaw


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--level", default="odin1_level")
    ap.add_argument("--sensor", default="odin1_base_link")
    ap.add_argument("--parent", default="odom")
    ap.add_argument("--expect-tilt", type=float, default=0.0)
    ap.add_argument("--seconds", type=float, default=4.0)
    args = ap.parse_args()

    rclpy.init()
    node = Node("check_level_frame")
    buf = Buffer()
    TransformListener(buf, node)
    n, worst_level, max_sensor_tilt, worst_dyaw, worst_dpos = 0, 0.0, 0.0, 0.0, 0.0
    end = time.time() + args.seconds
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
        try:
            lv = buf.lookup_transform(args.parent, args.level, rclpy.time.Time())
            sn = buf.lookup_transform(args.parent, args.sensor, rclpy.time.Time())
        except Exception:
            continue
        if lv.header.stamp != sn.header.stamp and abs(
                (lv.header.stamp.sec - sn.header.stamp.sec) + 1e-9 * (lv.header.stamp.nanosec - sn.header.stamp.nanosec)) > 0.15:
            continue
        n += 1
        lr, lp, ly = rpy(lv.transform.rotation)
        sr, sp, sy = rpy(sn.transform.rotation)
        worst_level = max(worst_level, abs(lr), abs(lp))
        max_sensor_tilt = max(max_sensor_tilt, abs(sr), abs(sp))
        worst_dyaw = max(worst_dyaw, abs(math.remainder(ly - sy, 2 * math.pi)))
        a, b = lv.transform.translation, sn.transform.translation
        worst_dpos = max(worst_dpos, abs(a.x - b.x), abs(a.y - b.y), abs(a.z - b.z))
    rclpy.shutdown()
    print(f"samples={n} level roll/pitch max={math.degrees(worst_level):.4f} deg, sensor tilt max="
          f"{math.degrees(max_sensor_tilt):.2f} deg, heading diff max={math.degrees(worst_dyaw):.2f} deg, "
          f"position diff max={worst_dpos:.4f} m")
    ok = n >= 10 and worst_level < 1e-6
    # the sway moves the sensor frame between samples taken at slightly different stamps: allow a small heading diff
    ok = ok and worst_dyaw < math.radians(1.5) and worst_dpos < 0.05
    if args.expect_tilt > 0:
        ok = ok and max_sensor_tilt > math.radians(0.3 * args.expect_tilt)
    print("LEVEL CHECK " + ("PASSED" if ok else "FAILED"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
