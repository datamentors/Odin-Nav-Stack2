"""ROS-free rule of the ONS2 safety gate (port of ros_ws/scripts/ons2_safety_gate_ros1.py).

Rule, unchanged from ROS 1 (checked once per second by the node):
  odometry: never seen after the start-up grace -> odom_no_data; older than 3 s -> odom_stale;
            position not finite -> odom_nan
  scan:     never seen after the grace -> scan_no_data; older than 3 s -> scan_stale;
            fewer than 5 ranges in (0.05, 30.0) m -> scan_few_points
  TF map -> base_link: lookup fails after the grace -> tf_lost; stamp > 0 and more than 3 s from now
            -> tf_stale (static/zero-stamp transforms are never stale)
Any reason -> trip (once): stop the planner, disable SRU, cancel the mission, 20 Hz zero /cmd_vel.
No reason while tripped -> release (stop the zero stream).
"""
import math

STALE_SEC = 3.0
ZERO_HZ = 20.0
GRACE_SEC = 10.0
MIN_SCAN_POINTS = 5
SCAN_RANGE = (0.05, 30.0)


def count_valid_ranges(ranges, lo=SCAN_RANGE[0], hi=SCAN_RANGE[1]):
    return sum(1 for r in ranges if lo < r < hi)


class GateRule:
    def __init__(self, t0, stale_sec=STALE_SEC, grace_sec=GRACE_SEC, min_scan_points=MIN_SCAN_POINTS):
        self.t0 = t0
        self.stale_sec = stale_sec
        self.grace_sec = grace_sec
        self.min_scan_points = min_scan_points
        self.odom_t = None
        self.odom_nan = False
        self.scan_t = None
        self.scan_pts = 0
        self.active = False
        self.trips = 0

    def on_odom(self, now, x, y, z):
        self.odom_t = now
        self.odom_nan = not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z))

    def on_scan(self, now, ranges):
        self.scan_t = now
        self.scan_pts = count_valid_ranges(ranges)

    def reasons(self, now, tf_ok, tf_stamp_sec=0.0, ros_now_sec=0.0):
        """tf_ok: the lookup succeeded; tf_stamp_sec / ros_now_sec: transform stamp and node clock (s)."""
        grace = (now - self.t0) < self.grace_sec
        out = []
        if self.odom_t is None:
            if not grace:
                out.append("odom_no_data")
        elif (now - self.odom_t) > self.stale_sec or self.odom_nan:
            out.append("odom_nan" if self.odom_nan else "odom_stale")

        if self.scan_t is None:
            if not grace:
                out.append("scan_no_data")
        elif (now - self.scan_t) > self.stale_sec or self.scan_pts < self.min_scan_points:
            out.append("scan_stale" if (now - self.scan_t) > self.stale_sec else "scan_few_points")

        if tf_ok:
            if tf_stamp_sec > 0 and abs(ros_now_sec - tf_stamp_sec) > self.stale_sec:
                out.append("tf_stale")
        elif not grace:
            out.append("tf_lost")
        return out

    def step(self, reasons):
        """Returns "trip", "release" or None, and updates the state (trip only once per episode)."""
        if reasons:
            if self.active:
                return None
            self.active = True
            self.trips += 1
            return "trip"
        if self.active:
            self.active = False
            return "release"
        return None
