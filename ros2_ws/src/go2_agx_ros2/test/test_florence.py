"""florence_relay: 3D from the Florence-2 /last boxes and the console text, against the recon fixtures."""
import json

import numpy as np

from go2_agx_ros2.logic import florence as F
from go2_agx_ros2.logic.geometry import DEFAULT_K


def last(fixtures):
    return json.loads((fixtures["dir"] / "florence_8740_last.json").read_text())


def test_ready_text_is_ros1(fixtures):
    assert fixtures["jsonl"]("florence_result.jsonl")[0]["msg"]["data"] == F.READY


def test_build_objects_3d_and_text(fixtures):
    lst = last(fixtures)
    depth = np.full((1296, 1600), 2.2045416831970215, np.float32)
    # intrinsics of the recon robot's Odin1, solved back from its /florence/objects_3d (fx, fy, skew as built-in)
    K = dict(DEFAULT_K, cx=796.68, cy=693.32)
    msg, lines, stamp = F.build_objects_3d(lst, depth, lst["stamp_ns"] / 1e9 + 0.1, "camera_link", K)
    ref = json.loads(fixtures["jsonl"]("florence_objects_3d.jsonl")[0]["msg"]["data"])
    assert list(msg) == list(ref) and msg["frame"] == "camera_link" and ref["frame"] == "camera_link"
    assert msg["phrase"] == "chair" and msg["seq"] == 1 and abs(msg["stamp"] - ref["stamp"]) < 1e-6
    o, r = msg["objects"][0], ref["objects"][0]
    assert list(o) == list(r)
    assert abs(o["z"] - r["z"]) < 1e-6 and abs(o["x"] - r["x"]) < 0.005 and abs(o["y"] - r["y"]) < 0.005 and abs(o["dist"] - r["dist"]) < 0.005
    assert lines == ["  #1 chair 1           2.25 m  12 deg right"]   # as in the ROS 1 /florence/result
    text = F.distances_text(msg["objects"], lines, stamp, stamp + 0.1, True, "chair", {"chair", "person"})
    ros1 = fixtures["jsonl"]("florence_result.jsonl")[-1]["msg"]["data"]
    assert ros1.endswith(text)


def test_no_lidar_points():
    lst = {"phrase": "cup", "seq": 2, "stamp_ns": 0, "objects": [
        {"label": "cup", "x0": 10, "y0": 10, "x1": 200, "y1": 200, "n": 1, "name": "cup 1", "direction": "ahead"}]}
    msg, lines, _ = F.build_objects_3d(lst, np.zeros((300, 300), np.float32), 5.0, "f", DEFAULT_K)
    assert msg["objects"] == [] and msg["stamp"] == 5.0
    assert lines == ["  #1 cup 1: no lidar points on it (too small/far): not saved"]


def test_search_detection():
    assert F.is_numbered_search("chair", "Found 1 ...")
    assert F.is_numbered_search("far chair", "Found 2 ...")
    assert not F.is_numbered_search("describe 2", "Found")
    assert not F.is_numbered_search("chair", "Nothing found")
    assert not F.is_numbered_search("list.yaml", "Found")
    assert F.is_send_command("clean") and F.is_send_command("send 2") and not F.is_send_command("sender")


def test_send_state_machine():
    s = F.SendState()
    assert s.command("send 1") == ("Nothing to send: search first (e.g. 'far chair').", None)
    msg = {"phrase": "chair", "seq": 1, "stamp": 1.0, "frame": "f",
           "objects": [{"n": 1, "name": "chair 1"}, {"n": 2, "name": "chair 2"}]}
    assert json.loads(s.searched(msg))["objects"] == msg["objects"]
    assert s.command("send off")[1] is None and not s.auto
    assert s.searched(msg) is None
    reply, out = s.command("send 2")
    assert reply == "Sent to YOLO: F2 chair 2 (from 'chair'). In the YOLO panel: 'list', 'go F2'."
    assert [o["n"] for o in json.loads(out)["objects"]] == [2]
    assert s.command("send 7")[0] == "No #7 in the last search 'chair' (it has #1, #2)."
    reply, out = s.command("clean")
    assert json.loads(out) == {"cleared": True, "objects": []}
