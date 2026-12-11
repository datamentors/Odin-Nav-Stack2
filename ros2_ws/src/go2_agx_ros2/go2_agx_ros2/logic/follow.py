"""Pure parts of follow (no ROS import). The same functions, with the same names, are in the ROS 1 bridge
(scripts/yolo_cmd_bridge.py): test/test_follow.py checks that both give the same numbers."""
import math
from collections import deque


def turn_request_deg(bearing, lead_deg, limit_deg=90.0):
    """What to ask /atomic_move/turn for so the robot ends FACING a person `bearing` degrees to the side.
    The turn service stops as soon as it is within its tolerance of the request (20 deg in our launch files): asked
    for 16 deg it does not move, asked for 40 it stops about 20 short. `lead_deg` is added on the same side so the
    turn ends near the person instead of that far before them."""
    if abs(bearing) < 1e-6:
        return 0.0
    want = abs(bearing) + max(0.0, lead_deg)
    return math.copysign(min(limit_deg, want), bearing)


def follow_speed(gap_m, bearing_deg, near, far, far_start_m, far_full_m, face_deg, max_bearing_deg, min_speed):
    """Reference speed (m/s) asked of the local planner while following.
    Distance: `near` up to far_start_m from the person, rising in a straight line to `far` at far_full_m.
    Heading: with the person more than face_deg to a side the speed falls in a straight line to min_speed at
    max_bearing_deg, so the planner turns toward them on a tighter arc instead of walking past (it is diff-drive
    with a capped turn rate: the slower it walks, the sharper it turns). The planner clamps the result to its own
    max_speed, so this never raises the speed above what its configuration allows."""
    far = max(near, far)
    if far_full_m <= far_start_m:
        v = far if gap_m >= far_start_m else near
    else:
        k = min(1.0, max(0.0, (gap_m - far_start_m) / (far_full_m - far_start_m)))
        v = near + k * (far - near)
    b = abs(bearing_deg)
    if b > face_deg and max_bearing_deg > face_deg:
        k = min(1.0, (b - face_deg) / (max_bearing_deg - face_deg))
        v = v - k * (v - min(min_speed, v))
    return max(0.0, v)


def reacquire_reach(locked, unseen_s, jump_m, assoc_m, speed_mps, max_m):
    """How far from the last position a detection may be and still be the followed person. Someone who stepped
    out of the picture kept walking: the longer unseen (after 0.5 s), the farther, up to max_m."""
    reach = jump_m if locked else assoc_m
    if unseen_s > 0.5:
        reach = min(max_m, max(reach, reach + speed_mps * unseen_s))
    return reach


class RateMeter:
    """Arrival rate of a topic over the last `window_s` seconds (Hz), from the local clock."""

    def __init__(self, window_s=3.0):
        self.window_s = window_s
        self._t = deque(maxlen=200)

    def tick(self, now):
        self._t.append(now)

    def hz(self, now):
        ts = [t for t in self._t if now - t <= self.window_s]
        if len(ts) < 2 or ts[-1] <= ts[0]:
            return 0.0
        return (len(ts) - 1) / (ts[-1] - ts[0])
