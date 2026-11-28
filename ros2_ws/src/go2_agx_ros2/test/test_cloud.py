"""cloud_status JSON against the real ROS 1 messages (recon fixtures)."""
import json
import math
from types import SimpleNamespace as NS

from go2_agx_ros2.logic import cloud as L

IDENT = {"robot_id": "unitree-go2-000", "env": "dev", "fleet": "madeira-lab", "source": "odin_cloud_publisher",
         "schema_version": "1.0.0"}


def ros1(fixtures, name, kind):
    for row in fixtures["jsonl"](name):
        d = json.loads(row["msg"]["data"])
        if d["payload"]["kind"] == kind:
            return d
    raise AssertionError(kind)


def test_envelope_same_keys_as_ros1(fixtures):
    ref = ros1(fixtures, "cloud_gateway_telemetry.jsonl", "odin.pose.v1")
    env = L.envelope(IDENT, {"kind": "odin.pose.v1"}, 1795868355.161, "id")
    assert list(env) == list(ref)
    assert env["timestamp"] == "2026-11-28T12:19:15.161Z" == ref["timestamp"]
    assert L.dumps(env).startswith('{"schema_version":"1.0.0","message_id":"id","timestamp"')


def test_pose_body_matches_ros1(fixtures):
    ref = ros1(fixtures, "cloud_gateway_telemetry.jsonl", "odin.pose.v1")["payload"]
    body = L.pose_body("restaurant_walls", 0.0049, (1.9771, -0.0632, 2.4351), 0.0, 1.0)
    payload = dict({"kind": "odin.pose.v1", "seq": 460, "t_robot": 1795868355.161}, **body)
    assert list(payload) == list(ref)
    assert payload == ref
    no_tf = L.pose_body("empty", 0.0)
    assert no_tf == {"map": "empty", "relocalized": False, "speed": 0.0}
    assert L.pose_body("m", 0, (0, 0, 0), 2.0, 1.0)["relocalized"] is False


def test_yolo_object_and_signature(fixtures):
    ref = ros1(fixtures, "cloud_gateway_telemetry.jsonl", "odin.detections.yolo.v1")["payload"]["objects"]
    o = L.yolo_object("chair", 0.9232, 0.4546, 0.0867, 2.2114, (0.51, 1.72))
    assert list(o) == list(ref[0])
    assert o["distance_m"] == 2.26 and o["bearing_deg"] == 11.6
    assert L.yolo_object("x", 0.5, 1, 0, 1, None)["map_x"] is None
    assert L.yolo_signature([o]) == (("chair", 2.5),)


def test_apply_tf_and_yaw():
    q = NS(x=0.0, y=0.0, z=math.sin(math.pi / 4), w=math.cos(math.pi / 4))
    t = NS(rotation=q, translation=NS(x=10.0, y=20.0, z=0.0))
    assert L.apply_tf(t, 0.0, 2.0, 0.0) == (8.0, 20.0)
    assert abs(L.yaw_of(q) - math.pi / 2) < 1e-9


def test_status_parts_match_ros1(fixtures):
    ref = ros1(fixtures, "cloud_gateway_status.jsonl", "odin.status.v1")["payload"]
    mp = L.map_part("restaurant_walls", 0.05, -10.916, -19.918, 0.0, 581, 1053, ref["map"]["sha256"])
    assert mp == ref["map"]
    m = NS(state="IDLE", mission_id="", current_waypoint_idx=0, total_waypoints=0,
           current_target=NS(position=NS(x=0.0, y=0.0)), distance_to_target_m=0.0, progress_percent=0.0,
           linear_vel=0.001, angular_vel=-0.011)
    assert L.nav_part(m) == ref["nav"]
    m.state = "NAVIGATING"
    m.current_target.position.x = 1.234
    assert L.nav_part(m)["goal"] == {"x": 1.23, "y": 0.0}
    sp = L.stack_part(100.0, {"odometry": 99.98, "yolo": 99.93}, [1, 2, 3], {"ons2": "ons2:go2"})
    assert list(sp) == ["inputs", "yolo_hz", "images"]
    assert sp["inputs"] == {"odometry": 0.02, "tf_map": None, "yolo": 0.07, "nav_status": None, "florence": None}
    assert sp["yolo_hz"] == 0.6


def test_florence_event_matches_ros1(fixtures):
    ref = ros1(fixtures, "cloud_gateway_events.jsonl", "odin.detections.florence.v1")["payload"]
    d = json.loads(fixtures["jsonl"]("florence_objects_3d.jsonl")[0]["msg"]["data"])
    body = L.florence_event(d)
    assert body == {k: ref[k] for k in ("phrase", "search_id", "image_stamp", "objects")}
    assert L.florence_event({"cleared": True, "objects": []}) == {"phrase": "", "search_id": None,
                                                                 "image_stamp": 0.0, "objects": []}


def test_status_due():
    r = {"nav_active_refresh_s": 2.0, "status_refresh_s": 10.0, "min_status_interval_s": 1.0}
    assert not L.status_due(5.0, False, False, r)
    assert L.status_due(5.0, True, False, r)
    assert L.status_due(1.5, False, True, r)
    assert not L.status_due(0.5, False, True, r)


def test_class_names_both_ways():
    assert L.parse_class_names('{"0": "person", "56": "chair"}') == {0: "person", 56: "chair"}
    assert L.parse_class_names('{"person": 0}') == {0: "person"}
