"""Timeout rule of the safety gate (logic/safety_gate.py) = ROS 1 ons2_safety_gate_ros1.py check_danger."""
import math

from go2_agx_ros2.logic.safety_gate import GateRule, count_valid_ranges

GOOD_SCAN = [1.0] * 10


def healthy(t0=0.0, now=20.0):
    g = GateRule(t0)
    g.on_odom(now, 1.0, 2.0, 0.0)
    g.on_scan(now, GOOD_SCAN)
    return g


def test_healthy_streams_no_reason():
    g = healthy()
    assert g.reasons(20.5, True, 100.0, 100.5) == []


def test_grace_hides_missing_streams_then_reports_them():
    g = GateRule(t0=0.0)
    assert g.reasons(9.9, False) == []
    assert g.reasons(10.1, False) == ["odom_no_data", "scan_no_data", "tf_lost"]


def test_grace_does_not_hide_a_stale_stream():
    g = GateRule(t0=0.0)
    g.on_odom(1.0, 0, 0, 0)
    g.on_scan(1.0, GOOD_SCAN)
    assert g.reasons(4.1, True) == ["odom_stale", "scan_stale"]


def test_odom_stale_after_3s_exactly_the_ros1_threshold():
    g = healthy(now=20.0)
    g.on_scan(23.0, GOOD_SCAN)
    assert g.reasons(23.0, True) == []        # 3.0 s: not yet (strictly greater, as ROS 1)
    assert g.reasons(23.01, True) == ["odom_stale"]


def test_scan_stale_and_few_points():
    g = healthy(now=20.0)
    g.on_odom(24.0, 0, 0, 0)
    assert g.reasons(24.0, True) == ["scan_stale"]
    g.on_scan(24.0, [0.01, 0.02, 40.0, 1.0, 2.0, 3.0, 4.0])   # 4 valid ranges
    assert g.reasons(24.0, True) == ["scan_few_points"]


def test_count_valid_ranges_bounds_are_open():
    assert count_valid_ranges([0.05, 30.0, 0.051, 29.99, float("inf"), float("nan")]) == 2


def test_odom_nan():
    g = healthy()
    g.on_odom(20.0, math.nan, 0.0, 0.0)
    assert g.reasons(20.1, True) == ["odom_nan"]


def test_tf_stale_uses_stamp_vs_clock_and_ignores_zero_stamp():
    g = healthy()
    assert g.reasons(20.1, True, 100.0, 103.5) == ["tf_stale"]
    assert g.reasons(20.1, True, 0.0, 103.5) == []      # static transform (stamp 0)
    assert g.reasons(20.1, False) == ["tf_lost"]


def test_trip_once_then_release():
    g = healthy()
    assert g.step(["odom_stale"]) == "trip"
    assert g.step(["odom_stale"]) is None
    assert g.step(["odom_stale", "scan_stale"]) is None
    assert g.active and g.trips == 1
    assert g.step([]) == "release"
    assert g.step([]) is None
    assert g.step(["tf_lost"]) == "trip"
    assert g.trips == 2
