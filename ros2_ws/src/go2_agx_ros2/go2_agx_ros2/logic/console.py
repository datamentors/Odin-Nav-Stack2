"""Pure command parsing and console text of yolo_cmd_bridge (no ROS import).

The text formats are byte-for-byte those of scripts/yolo_cmd_bridge.py (ROS 1): the supervisor
(dm-voice_robot_demo go2-voice-scripts/go2_stack.py) parses them with regular expressions.
"""
import re

READY = ("Ready. /yolo/command: list | chair | go N | follow N | stop | reset | go F1 (Florence-2 objects) | "
         "go F1 1 F3 5 [wait 5] (several stops) | forget")
THEIR_CONSOLE_HEADER = "\n\n--- their yolo console ---\n"
# ROS 1 typed every other command into THEIR object_query_node (tmux). That node does not exist in the
# ROS 2 stack: without a tmux target this line stands in for its answer.
NO_THEIR_CONSOLE = "(their object_query_node is not part of the ROS 2 stack)"

_MULTI = re.compile(r"^go\s+(.+?)(?:\s+wait\s+(\d+(?:\.\d+)?))?$")
_FLO = re.compile(r"^(go|follow)\s+f(\d+)$")


def parse_command(text, default_dwell=3.0):
    """/yolo/command text -> dict with 'kind' and its arguments, in the same order of checks as ROS 1.
    kinds: empty, stop, reset, forget, multi_go(tokens, dwell), florence(verb, n), number(verb, n), query(low)."""
    cmd = (text or "").strip().replace("\n", " ")
    low = cmd.lower()
    if not cmd:
        return {"kind": "empty", "cmd": cmd, "low": low}
    parts = low.split()
    base = {"cmd": cmd, "low": low}
    if low == "stop":
        return dict(base, kind="stop")
    if low in ("reset", "clear", "reset all", "cancel all", "clear all"):
        return dict(base, kind="reset")
    if low in ("forget", "forget florence", "clear florence"):
        return dict(base, kind="forget")
    mm = _MULTI.match(low)
    if mm:
        toks = mm.group(1).split()
        if len(toks) > 1 or mm.group(2):
            return dict(base, kind="multi_go", tokens=toks,
                        dwell=float(mm.group(2)) if mm.group(2) else default_dwell)
    mf = _FLO.match(low)
    if mf:
        return dict(base, kind="florence", verb=mf.group(1), n=int(mf.group(2)))
    if len(parts) == 2 and parts[0] in ("go", "follow") and parts[1].isdigit():
        return dict(base, kind="number", verb=parts[0], n=int(parts[1]))
    return dict(base, kind="query")


def shows_table(low):
    """ROS 1: the object table follows every query except move/classes/voice/mode/quit/exit."""
    return low == "list" or not low.startswith(("move", "classes", "voice", "mode", "quit", "exit"))


def object_rows(dets, only=None):
    """dets: [{cls, conf, x, y, z, (mx, my)}] of the last 3D frame (camera frame).
    -> objects like yolo_cmd_bridge.objects(): sorted by distance, 'nodepth' for points at 0,0,0."""
    from .geometry import camera_dist_angle, camera_side
    out = []
    for d in dets:
        cls = d["cls"]
        if only and only not in cls.lower():
            continue
        x, y, z = d["x"], d["y"], d["z"]
        if abs(x) < 1e-6 and abs(y) < 1e-6 and abs(z) < 1e-6:
            out.append({"cls": cls, "conf": d["conf"], "nodepth": True})
            continue
        dist, ang = camera_dist_angle(x, z)
        o = {"cls": cls, "conf": d["conf"], "dist": dist, "side": camera_side(ang), "nodepth": False,
             "mx": d.get("mx"), "my": d.get("my")}
        out.append(o)
    out.sort(key=lambda o: o.get("dist", 99))
    return out


def table(objs, numbered_list, have_msg=True, age=0.0):
    """The 'list' table. Fills numbered_list with the numbered objects (n = 1, 2 ...)."""
    if not have_msg:
        return "(no 3D detections received yet)"
    if age > 2.0:
        return "(YOLO has seen nothing for %.0f s)" % age
    if not objs:
        return "(no matching object in the last frame)"
    rows, n = [], 0
    for o in objs:
        if o["nodepth"]:
            rows.append(f"  -  {o['cls']:<12} {o['conf']:4.2f}   no depth (their detector put it at 0,0,0)")
            continue
        n += 1
        o["n"] = n
        numbered_list.append(o)
        rows.append(f" {n:>2}  {o['cls']:<12} {o['conf']:4.2f}   {o['dist']:5.2f} m   {o['side']}")
    return ("Objects (last frame) - use: go N | follow N | stop\n"
            " #   Class        Conf    Dist      Direction\n" + "\n".join(rows))


def flo_table(objs, pose, phrase, age, ttl):
    """Florence-2 block appended to 'list'. pose = (rx, ry, ryaw) or None."""
    from .geometry import map_relative_side
    if not objs:
        return ""
    rows = []
    for o in objs:
        if pose is None:
            rows.append(f" {o['id']:>3}  {o['name']:<16}  (no robot pose)")
            continue
        d, side = map_relative_side(o["mx"], o["my"], pose[0], pose[1], pose[2])
        rows.append(f" {o['id']:>3}  {o['name']:<16}  {d:5.2f} m   {side}")
    return ("\n\nFlorence-2 objects ('%s', found %.0f s ago, kept %.0f min) - use: go F1\n" % (phrase, age, ttl / 60)
            + "\n".join(rows))


def florence_received(objs, phrase, known):
    """Console line when /florence/objects_3d arrives."""
    return ("> Florence-2 sent %d '%s'%s:\n" % (len(objs), phrase, "" if known else " (YOLO does NOT know this object)")
            + "\n".join("  %s  %-16s %5.2f m  (map %.2f, %.2f)" % (o["id"], o["name"], o["dist0"], o["mx"], o["my"])
                        for o in objs) + ("\nUse: go F1 ... | list | forget" if objs else ""))


def follow_line(cls, L, bearing, what):
    return "> follow %s: %.1f m, %+.0f deg - %s" % (cls, L, bearing, what)


def follow_lost_line(cls, lost_sec):
    return ("> follow %s: target LOST (not seen for %.0f s). Robot stopped; 'stop' or 'follow N' again."
            % (cls, lost_sec))
