"""Follow: the pure parts (logic/follow.py), their copies in the ROS 1 bridge, and one run of the ROS 1 follow
loop against stubbed ROS (no robot, no ROS install): what it publishes when the person is ahead, far, to a side."""
import importlib.util
import math
import pathlib
import sys
import threading
import time
import types

import pytest

from go2_agx_ros2.logic import follow as F

REPO = pathlib.Path(__file__).resolve().parents[4]
ROS1_BRIDGE = REPO / "scripts" / "yolo_cmd_bridge.py"


def _load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


SPEED = dict(near=0.4, far=0.55, far_start_m=2.5, far_full_m=3.5, face_deg=10.0, max_bearing_deg=50.0, min_speed=0.2)


# ------------------------------------------------------------------ pure
def test_turn_request_adds_the_lead_on_the_same_side():
    assert F.turn_request_deg(16.0, 12.0) == pytest.approx(28.0)      # 16 alone is inside the turn's 20 deg tolerance
    assert F.turn_request_deg(-40.0, 12.0) == pytest.approx(-52.0)
    assert F.turn_request_deg(85.0, 12.0) == pytest.approx(90.0)      # capped
    assert F.turn_request_deg(-170.0, 12.0) == pytest.approx(-90.0)
    assert F.turn_request_deg(30.0, 0.0) == pytest.approx(30.0)       # lead off = as before
    assert F.turn_request_deg(0.0, 12.0) == 0.0


def test_follow_speed_by_distance():
    assert F.follow_speed(1.8, 0.0, **SPEED) == pytest.approx(0.4)    # near: the pace it had
    assert F.follow_speed(2.5, 0.0, **SPEED) == pytest.approx(0.4)
    assert F.follow_speed(3.0, 0.0, **SPEED) == pytest.approx(0.475)  # half way up the ramp
    assert F.follow_speed(3.5, 0.0, **SPEED) == pytest.approx(0.55)
    assert F.follow_speed(9.0, 0.0, **SPEED) == pytest.approx(0.55)
    flat = dict(SPEED, far=0.3)                                       # far below near: never slower when far
    assert F.follow_speed(9.0, 0.0, **flat) == pytest.approx(0.4)


def test_follow_speed_slows_when_the_person_is_to_a_side():
    assert F.follow_speed(2.0, 10.0, **SPEED) == pytest.approx(0.4)   # within the facing band: full pace
    assert F.follow_speed(2.0, -30.0, **SPEED) == pytest.approx(0.3)  # half way to the stop bearing
    assert F.follow_speed(2.0, 50.0, **SPEED) == pytest.approx(0.2)
    assert F.follow_speed(2.0, 80.0, **SPEED) == pytest.approx(0.2)
    assert F.follow_speed(4.0, 50.0, **SPEED) == pytest.approx(0.2)   # far AND to a side: turning wins
    last = 1.0
    for b in range(0, 60, 5):                                         # never rises as the bearing grows
        v = F.follow_speed(3.0, float(b), **SPEED)
        assert v <= last + 1e-9
        last = v


def test_reacquire_reach_grows_with_the_time_unseen():
    args = dict(jump_m=0.8, assoc_m=1.5, speed_mps=0.8, max_m=2.5)
    assert F.reacquire_reach(True, 0.0, **args) == pytest.approx(0.8)
    assert F.reacquire_reach(False, 0.0, **args) == pytest.approx(1.5)
    assert F.reacquire_reach(True, 1.0, **args) == pytest.approx(1.6)
    assert F.reacquire_reach(True, 10.0, **args) == pytest.approx(2.5)


def test_rate_meter():
    m = F.RateMeter(window_s=3.0)
    assert m.hz(0.0) == 0.0
    for i in range(31):
        m.tick(100.0 + i * 0.1)                                       # 10 Hz for 3 s
    assert m.hz(103.0) == pytest.approx(10.0, rel=0.02)
    assert m.hz(110.0) == 0.0                                         # nothing recent


def test_planner_ref_speed_choice():
    # by path: importing the neupan package needs its solver stack
    eff = _load(REPO / "NeuPAN" / "neupan" / "util" / "follow_speed.py", "follow_speed").effective_ref_speed
    kw = dict(stale_s=1.5, v_min=0.2, v_max=0.4)
    assert eff(0.4, None, None, **kw) == 0.4                          # never asked
    assert eff(0.4, 0.3, 0.2, **kw) == pytest.approx(0.3)             # fresh, lower
    assert eff(0.4, 0.55, 0.2, **kw) == pytest.approx(0.4)            # cannot exceed the planner's max_speed
    assert eff(0.4, 0.55, 0.2, stale_s=1.5, v_min=0.2, v_max=0.6) == pytest.approx(0.55)
    assert eff(0.4, 0.05, 0.2, **kw) == pytest.approx(0.2)            # floor
    assert eff(0.4, 0.2, 5.0, **kw) == 0.4                            # stale: the planner's own speed again
    assert eff(0.4, float("nan"), 0.1, **kw) == 0.4
    assert eff(0.4, 0.55, 0.2, governed=0.3, **kw) == pytest.approx(0.3)   # the curvature governor still wins


# ------------------------------------------------------------------ the ROS 1 bridge against stubbed ROS
class _Msg:
    def __init__(self, **kw):
        self.__dict__.update(kw)


def _pose_stamped():
    return _Msg(header=_Msg(frame_id="", stamp=None),
                pose=_Msg(position=_Msg(x=0.0, y=0.0, z=0.0), orientation=_Msg(x=0.0, y=0.0, z=0.0, w=1.0)))


class Rig:
    """Stub rospy / tf2_ros / message modules, load scripts/yolo_cmd_bridge.py, run its main() in a thread."""

    def __init__(self, monkeypatch, tmp_path, **env):
        self.pubs, self.subs, self.calls, self.warnings = {}, {}, [], []
        self.pose = [0.0, 0.0, 0.0]                      # robot x, y, yaw on the map
        self.done = threading.Event()
        rig = self
        for k, v in dict({"GO2_LOG_DIR": str(tmp_path)}, **env).items():
            monkeypatch.setenv(k, str(v))

        class Publisher:
            def __init__(self, topic, *_a, **_k):
                self.topic = topic
                rig.pubs.setdefault(topic, [])

            def publish(self, msg):
                rig.pubs[self.topic].append(msg)

        def service_proxy(name, _type=None):
            def call(*args):
                rig.calls.append((name, args))
                return _Msg(success=True, message="ok", accepted=True)
            return call

        t = types.SimpleNamespace
        rospy = types.ModuleType("rospy")
        rospy.init_node = lambda *_a, **_k: None
        rospy.Publisher = Publisher
        rospy.Subscriber = lambda topic, _t, cb, **_k: rig.subs.__setitem__(topic, cb)
        rospy.ServiceProxy = service_proxy
        rospy.wait_for_service = lambda *_a, **_k: None
        rospy.is_shutdown = lambda: rig.done.is_set()
        rospy.spin = lambda: rig.done.wait()
        rospy.sleep = time.sleep
        rospy.Time = type("Time", (), {"__init__": lambda self, *_a: None, "now": staticmethod(lambda: 0),
                                       "from_sec": staticmethod(lambda s: s)})
        rospy.Duration = lambda *_a: None
        rospy.loginfo = rospy.logwarn = lambda *a, **_k: None
        rospy.logwarn_throttle = lambda _p, text: rig.warnings.append(text)

        class Buffer:
            def lookup_transform(self, target, source, *_a):
                if (target, source) == ("map", "base_link"):
                    x, y, yaw = rig.pose
                    return t(transform=t(translation=t(x=x, y=y, z=0.0),
                                         rotation=t(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))))
                return t(transform=t(translation=t(x=0.0, y=0.0, z=0.0), rotation=t(x=0.0, y=0.0, z=0.0, w=1.0)))

        mods = {"rospy": rospy,
                "tf2_ros": t(Buffer=Buffer, TransformListener=lambda *_a: None),
                "std_msgs": t(), "std_msgs.msg": t(String=_Msg, Empty=_Msg, Float32=_Msg),
                "std_srvs": t(), "std_srvs.srv": t(SetBool=object, Trigger=object),
                "geometry_msgs": t(), "geometry_msgs.msg": t(PoseStamped=_pose_stamped, Twist=object),
                "vision_msgs": t(), "vision_msgs.msg": t(Detection3DArray=object),
                "visualization_msgs": t(), "visualization_msgs.msg": t(Marker=_Msg, MarkerArray=lambda: _Msg(markers=[])),
                "nav_interfaces": t(), "nav_interfaces.msg": t(FollowTarget=lambda: _Msg(header=_Msg())),
                "nav_interfaces.srv": t(FollowSearch=object, FollowSearchRequest=lambda: _Msg()),
                "atomic_move": t(), "atomic_move.srv": t(Turn=object)}
        for name, mod in mods.items():
            monkeypatch.setitem(sys.modules, name, mod)
        spec = importlib.util.spec_from_file_location("yolo_cmd_bridge_ros1", ROS1_BRIDGE)
        self.mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.mod)
        threading.Thread(target=self.mod.main, daemon=True).start()
        assert self.wait(lambda: "/yolo/command" in self.subs)

    @staticmethod
    def wait(pred, timeout=4.0):
        end = time.time() + timeout
        while time.time() < end:
            if pred():
                return True
            time.sleep(0.02)
        return False

    def person_at(self, mx, my):
        """A person detection in the camera frame. The stub TF map <- camera is the identity, and the camera
        convention is x right, y down, z forward: the bridge reads map (x, y) = camera (x, y) here."""
        det = _Msg(results=[_Msg(id=0, score=0.9)], bbox=_Msg(center=_Msg(position=_Msg(x=mx, y=my, z=0.001))))
        self.subs["/yolo_detections_3d"](_Msg(header=_Msg(frame_id="map", stamp=None), detections=[det]))

    def follow(self, mx, my):
        self.mod.names["0"] = "person"
        self.person_at(mx, my)
        self.mod.numbered[:] = [{"n": 1, "cls": "person", "conf": 0.9, "mx": mx, "my": my, "dist": math.hypot(mx, my),
                                 "side": "ahead"}]
        self.subs["/yolo/command"](_Msg(data="follow 1"))
        assert self.wait(lambda: self.mod.follow["on"])

    def feed(self, mx, my, seconds, hz=10.0):
        end = time.time() + seconds
        while time.time() < end:
            self.person_at(mx, my)
            time.sleep(1.0 / hz)

    def stop(self):
        self.subs["/yolo/command"](_Msg(data="stop"))
        self.wait(lambda: not self.mod.follow["on"])
        self.done.set()


@pytest.fixture
def rig(monkeypatch, tmp_path):
    r = Rig(monkeypatch, tmp_path)
    yield r
    r.stop()


def test_ros1_copies_give_the_same_numbers(rig):
    m = rig.mod
    for b in (-170.0, -40.0, -16.0, 0.0, 16.0, 85.0):
        assert m.turn_request_deg(b, 12.0) == F.turn_request_deg(b, 12.0)
    for gap in (1.0, 2.5, 3.0, 4.0):
        for b in (0.0, 20.0, -45.0, 70.0):
            assert m.follow_speed(gap, b, **SPEED) == F.follow_speed(gap, b, **SPEED)
    for unseen in (0.0, 0.6, 3.0):
        for locked in (True, False):
            assert m.reacquire_reach(locked, unseen, 0.8, 1.5, 0.8, 2.5) == F.reacquire_reach(locked, unseen, 0.8, 1.5, 0.8, 2.5)
    assert m.FOLLOW_HZ == 5.0 and m.FOLLOW_TURN_LEAD_DEG == 12.0


def test_ros1_follow_walks_with_fresh_goals_and_a_speed(rig):
    rig.follow(3.0, 0.0)                                   # 3 m straight ahead
    rig.feed(3.0, 0.0, 1.2)
    goals, speeds = rig.pubs["/waypoint_manager/dynamic_goal"], rig.pubs["/neupan/follow_ref_speed"]
    assert len(goals) >= 4, "goals at the loop rate (5 Hz), not 2 Hz"       # 2 Hz would give 2 in 1.2 s
    assert goals[-1].pose.position.x == pytest.approx(3.0 - rig.mod.FOLLOW_GAP, abs=0.05)
    assert speeds and speeds[-1].data == pytest.approx(0.475, abs=0.01)     # 3 m: half way up the ramp
    assert rig.pubs["/waypoint_manager/follow_target"][-1].valid
    assert not rig.warnings, rig.warnings                                   # the loop swallows exceptions: none allowed
    assert not [c for c in rig.calls if c[0] == "/atomic_move/turn"]


def test_ros1_follow_slows_down_when_the_person_moves_to_a_side_while_walking(rig):
    rig.follow(3.0, 0.0)
    rig.feed(3.0, 0.0, 0.8)
    rig.pubs["/neupan/follow_ref_speed"].clear()
    for i in range(1, 6):                                  # steps to the left, 0.3 m at a time, to ~30 deg
        rig.feed(3.0 - 0.08 * i, 0.3 * i, 0.3)
    rig.feed(2.6, 1.5, 0.6)
    speeds = [m.data for m in rig.pubs["/neupan/follow_ref_speed"]]
    assert speeds and speeds[-1] < 0.35                    # slower than the near pace: turns toward them
    assert speeds[-1] >= rig.mod.FOLLOW_MIN_SPEED
    assert not rig.pubs["/neupan/stop"] or rig.mod.follow["moving"]   # not stopped for a 30 deg step
    assert not rig.warnings, rig.warnings


def test_ros1_follow_standing_turn_asks_for_more_than_the_bearing(rig):
    rig.follow(1.6, 0.5)                                   # close (no walking) and ~17 deg to the left
    rig.feed(1.6, 0.5, 1.0)
    turns = [c[1][0] for c in rig.calls if c[0] == "/atomic_move/turn"]
    assert turns, "a 17 deg bearing must still start a turn"
    assert turns[0] == pytest.approx(math.degrees(math.atan2(0.5, 1.6)) + 12.0, abs=1.5)
    assert not rig.pubs["/waypoint_manager/dynamic_goal"]  # standing: no goal sent
    assert not rig.warnings, rig.warnings


def test_ros1_follow_stops_the_mask_and_the_robot_when_the_person_is_gone(rig):
    rig.follow(3.0, 0.0)
    rig.feed(3.0, 0.0, 0.8)
    assert rig.mod.follow["moving"]
    n_speed = None
    assert rig.wait(lambda: not rig.mod.follow["moving"], 3.0)             # no detections any more -> hold
    n_speed = len(rig.pubs["/neupan/follow_ref_speed"])
    assert rig.pubs["/neupan/stop"]
    assert rig.wait(lambda: not rig.pubs["/waypoint_manager/follow_target"][-1].valid, 3.0)
    time.sleep(0.5)
    assert len(rig.pubs["/neupan/follow_ref_speed"]) == n_speed            # no speed asked while not walking
