"""Reference speed while following a person (go2_agx, Dec 2026). No ROS import.

The follow bridge (scripts/yolo_cmd_bridge.py) asks for a reference speed on a topic while it sends follow goals:
faster when the person is far, slower when they are to a side. This picks the speed the planner uses."""


def effective_ref_speed(base, asked, age_s, stale_s, v_min, v_max, governed=None):
    """base: the planner's own ref_speed. asked: the last speed asked for (None = never), age_s seconds ago.
    A request older than stale_s (the follow ended or its sender died) is ignored: back to base.
    A fresh request is clamped to [v_min, v_max]; v_max is the planner's max_speed, so a request can never raise
    the speed above the planner configuration. governed: the curvature governor's speed when it is on; the lower
    of the two wins."""
    v = base
    if asked is not None and age_s is not None and 0.0 <= age_s <= stale_s and asked == asked:   # not NaN
        v = min(max(float(asked), min(v_min, v_max)), v_max)
    if governed is not None:
        v = min(v, governed)
    return v
