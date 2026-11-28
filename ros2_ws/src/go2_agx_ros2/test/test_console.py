"""yolo_cmd_bridge text and command parsing against the real ROS 1 console (recon 28 Nov 2026)."""
import json
import math
import re

from go2_agx_ros2.logic import console as C

# the supervisor's own regular expressions (go2-voice-scripts/go2_stack.py)
_ROW = re.compile(r"^\s*(\d+)\s+(.+?)\s+(\d\.\d\d)\s+(\d+\.\d\d) m\s+(.+?)\s*$")
_FLO_ROW = re.compile(r"^\s*(F\d+)\s+(.+?)\s+(\d+\.\d\d) m\s+(.+?)\s*$")
_FOLLOW = re.compile(r"^> follow (.+?): (\d+(?:\.\d+)?) m, ([+-]?\d+) deg - (.*)$")
_FOLLOW_LOST = re.compile(r"^> follow (.+?): target LOST")


def dets_from_fixture(msg, names):
    out = []
    for d in msg["detections"]:
        r = d["results"][0]
        p = d["bbox"]["center"]["position"]
        out.append({"cls": names.get(str(r["id"]), str(r["id"])), "conf": r["score"], "x": p["x"], "y": p["y"],
                    "z": p["z"], "mx": 0.5, "my": 1.7})
    return out


def test_parse_commands():
    p = C.parse_command
    assert p("")["kind"] == "empty"
    assert p("  stop ")["kind"] == "stop"
    for w in ("reset", "clear", "reset all", "cancel all", "clear all", "RESET"):
        assert p(w)["kind"] == "reset"
    assert p("forget")["kind"] == "forget"
    c = p("go 1")
    assert (c["kind"], c["verb"], c["n"]) == ("number", "go", 1)
    c = p("follow 12")
    assert (c["kind"], c["verb"], c["n"]) == ("number", "follow", 12)
    c = p("go F1")
    assert (c["kind"], c["verb"], c["n"]) == ("florence", "go", 1)
    c = p("follow f3")
    assert (c["kind"], c["verb"], c["n"]) == ("florence", "follow", 3)
    c = p("go F1 1 F3 5 wait 5")
    assert c["kind"] == "multi_go" and c["tokens"] == ["f1", "1", "f3", "5"] and c["dwell"] == 5.0
    c = p("go f1 wait 2.5")
    assert c["kind"] == "multi_go" and c["tokens"] == ["f1"] and c["dwell"] == 2.5
    c = p("go 1 2")
    assert c["kind"] == "multi_go" and c["dwell"] == 3.0
    assert p("list")["kind"] == "query"
    assert p("chair")["kind"] == "query"
    assert p("follow 1 2")["kind"] == "query"          # as ROS 1: not a follow
    assert p("go\nF1")["cmd"] == "go F1"               # newlines become spaces


def test_list_matches_ros1_console(fixtures):
    names = json.loads(fixtures["jsonl"]("yolo_class_names.jsonl")[0]["msg"]["data"])
    msg = fixtures["jsonl"]("yolo_detections_3d.jsonl")[0]["msg"]
    numbered = []
    text = "> list\n" + C.table(C.object_rows(dets_from_fixture(msg, names)), numbered) + C.THEIR_CONSOLE_HEADER
    ros1 = fixtures["jsonl"]("yolo_console.jsonl")[0]["msg"]["data"]
    ours_head = text.split("--- their yolo console")[0]
    ros1_head = ros1.split("--- their yolo console")[0]
    # the recorded console was 0.3 s before this detection: same text up to the cm of distance
    assert ours_head.splitlines()[:3] == ros1_head.splitlines()[:3]
    assert ours_head.splitlines()[3] == "  1  chair        0.92    2.26 m   11 deg right"
    assert ros1_head.splitlines()[3] == "  1  chair        0.92    2.26 m   11 deg right"
    m = _ROW.match(ours_head.splitlines()[3])
    assert m and m.group(2) == "chair" and m.group(5) == "11 deg right"
    assert numbered[0]["n"] == 1 and numbered[0]["mx"] == 0.5


def test_table_empty_states():
    assert C.table([], [], have_msg=False) == "(no 3D detections received yet)"
    assert C.table([], [], age=3.2) == "(YOLO has seen nothing for 3 s)"
    assert C.table([], [], age=0.1) == "(no matching object in the last frame)"
    rows = C.object_rows([{"cls": "chair", "conf": 0.5, "x": 0.0, "y": 0.0, "z": 0.0}])
    t = C.table(rows, [])
    assert "  -  chair        0.50   no depth (their detector put it at 0,0,0)" in t


def test_object_rows_sorting_filter_and_sides():
    dets = [{"cls": "person", "conf": 0.8, "x": -1.0, "y": 0.0, "z": 2.0},
            {"cls": "chair", "conf": 0.9, "x": 0.1, "y": 0.0, "z": 1.0},
            {"cls": "dining table", "conf": 0.7, "x": 0.0, "y": 0.0, "z": 4.0}]
    rows = C.object_rows(dets)
    assert [r["cls"] for r in rows] == ["chair", "person", "dining table"]
    assert rows[0]["side"] == "ahead"
    assert rows[1]["side"] == "26 deg left"            # x negative = left
    assert [r["cls"] for r in C.object_rows(dets, "table")] == ["dining table"]


def test_florence_table_and_received_text():
    objs = [{"id": "F1", "name": "chair 1", "label": "chair", "mx": 0.51, "my": 1.73, "dist0": 2.25}]
    t = C.flo_table(objs, (0.0, 0.0, math.radians(70)), "chair", 3.0, 600.0)
    assert t.startswith("\n\nFlorence-2 objects ('chair', found 3 s ago, kept 10 min) - use: go F1\n")
    row = t.splitlines()[-1]
    m = _FLO_ROW.match(row)
    assert m and m.group(1) == "F1" and m.group(2) == "chair 1" and m.group(4) == "ahead"
    assert C.flo_table(objs, None, "chair", 1, 600).splitlines()[-1] == "  F1  chair 1           (no robot pose)"
    r = C.florence_received(objs, "chair", True)
    assert r == ("> Florence-2 sent 1 'chair':\n  F1  chair 1" + " " * 9 + "  2.25 m  (map 0.51, 1.73)\n"
                 "Use: go F1 ... | list | forget")
    assert "(YOLO does NOT know this object)" in C.florence_received(objs, "fire extinguisher", False)


def test_follow_lines_parse_with_supervisor_regex():
    m = _FOLLOW.match(C.follow_line("chair", 2.6, -9.2, "walking"))
    assert m and m.groups() == ("chair", "2.6", "-9", "walking")
    assert _FOLLOW_LOST.match(C.follow_lost_line("person", 4.0))


def test_shows_table():
    assert C.shows_table("list") and C.shows_table("chair")
    assert not C.shows_table("classes") and not C.shows_table("move to the chair")
