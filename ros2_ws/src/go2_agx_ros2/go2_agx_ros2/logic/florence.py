"""Pure logic of florence_relay (ROS 2 port of go2_agx/agx/florence_cmd_relay.py). No ROS import."""
import json
import math

NOT_A_SEARCH = ("describe", "desc", "show", "list", "last", "check", "help", "all")

READY = ("Ready. Send an English word to /florence/command (chair, table, person, fire extinguisher ...): "
         "every object found gets a name and number (chair 1, chair 2 ...) on /inspection/annotated/compressed "
         "and is sent to YOLO as F1, F2 ... ('list', 'go F1'); 'send off' = choose what to send, 'clean' = remove. "
         "Then: far <word> (looks farther, ~12 s) | describe N | show | check <word> | all.")
BUSY = "Busy with the previous request, try again in a moment."


def is_send_command(q):
    low = q.strip().lower()
    return low == "clean" or low.split()[:1] == ["send"]


def is_numbered_search(q, text):
    """Only a numbered search ('chair', 'far chair') gets lidar distances and goes to YOLO."""
    low = q.strip().lower()
    first = low.split()[0] if low else ""
    return bool(first and first not in NOT_A_SEARCH and not low.endswith((".yaml", ".yml", ".json"))
                and text.startswith("Found"))


def object_3d(depth, o, K):
    """20th percentile of the lidar depth in the box shrunk 10 %, pinhole unprojection of the box centre.
    depth: numpy HxW metres. o: {x0, y0, x1, y1}. Returns (x, y, z) in the camera frame or None."""
    import numpy as np
    h, w = depth.shape[:2]
    x0, y0, x1, y1 = o["x0"], o["y0"], o["x1"], o["y1"]
    bw, bh = x1 - x0, y1 - y0
    xa, xb = int(np.clip(x0 + 0.1 * bw, 0, w - 1)), int(np.clip(x1 - 0.1 * bw, 1, w))
    ya, yb = int(np.clip(y0 + 0.1 * bh, 0, h - 1)), int(np.clip(y1 - 0.1 * bh, 1, h))
    v = depth[ya:yb, xa:xb]
    v = v[np.isfinite(v) & (v > 0.15) & (v < 40.0)]
    if v.size < (20 if bw * bh > 4000 else 5):
        return None
    z = float(np.percentile(v, 20))
    u, vv = (x0 + x1) / 2.0, (y0 + y1) / 2.0
    my = (vv - K["cy"]) / K["fy"]
    mx = (u - K["cx"] - K["skew"] * my) / K["fx"]
    return mx * z, my * z, z


def build_objects_3d(last, depth, dst, frame, K):
    """last = GET /last of the Florence-2 service; depth image closest to the photo (dst = its stamp, s).
    Returns (objects_3d dict, text lines, stamp)."""
    stamp = (last.get("stamp_ns") or 0) / 1e9
    out, lines = [], []
    for o in last.get("objects", []):
        p = object_3d(depth, o, K)
        if p is None:
            lines.append("  #%d %s: no lidar points on it (too small/far): not saved" % (o["n"], o["name"]))
            continue
        x, y, z = p
        dist = math.hypot(x, z)
        out.append({"n": o["n"], "name": o["name"], "label": o["label"], "x": x, "y": y, "z": z, "dist": dist,
                    "direction": o.get("direction", "")})
        lines.append("  #%d %-16s %5.2f m  %s" % (o["n"], o["name"], dist, o.get("direction", "")))
    msg = {"phrase": last.get("phrase"), "seq": last.get("seq"), "stamp": stamp if stamp > 0 else dst,
           "frame": frame, "objects": out}
    return msg, lines, stamp


def distances_text(out, lines, stamp, dst, auto, label, yolo_names):
    head = "\nDistances (lidar, %.1f s from the photo):" % abs(dst - stamp) if stamp > 0 else "\nDistances (lidar):"
    if not out:
        tail = ""
    elif auto:
        tail = "\nSent to YOLO as %s ('list', 'go F1'). Not wanted? 'clean'." % ", ".join("F%d" % o["n"] for o in out)
    else:
        tail = "\nNOT sent to YOLO (send off). Choose: 'send 2' (only #2), 'send 2 3', 'send all'."
    known = label in yolo_names
    if out and not known:
        tail += "\nYOLO does NOT know '%s': only Florence-2 can find it." % label
    elif out:
        tail += "\nYOLO also knows '%s' (its own numbers are in 'list' too)." % label
    return head + "\n" + "\n".join(lines) + tail


class SendState:
    """'send on|off|all|N ..' and 'clean': what reaches YOLO on /florence/objects_3d."""

    def __init__(self):
        self.auto = True
        self.last = None      # 3D result of the last search (sent or not)
        self.sent = {}

    def searched(self, msg):
        """After a numbered search. Returns the JSON text to publish, or None (manual mode)."""
        self.last, self.sent = msg, {}
        if self.auto:
            self.sent = {o["n"]: o for o in msg["objects"]}
            return json.dumps(msg)
        return None

    def command(self, q):
        """Returns (reply text, JSON text to publish on /florence/objects_3d or None)."""
        low = q.strip().lower()
        parts = low.split()
        if low == "clean":
            self.sent = {}
            return ("Cleaned: no Florence-2 objects in YOLO any more (purple markers gone in ~3 s).",
                    json.dumps({"cleared": True, "objects": []}))
        if low == "send on":
            self.auto = True
            return "Automatic: every new search is sent to YOLO as F1, F2 ... ('send off' = manual).", None
        if low == "send off":
            self.auto = False
            return ("Manual: new searches are NOT sent to YOLO. After a search: 'send 2', 'send 2 3' or 'send all'. "
                    "('send on' = automatic again)"), None
        last = self.last
        if not last or not last.get("objects"):
            return "Nothing to send: search first (e.g. 'far chair').", None
        objs = {o["n"]: o for o in last["objects"]}
        if parts[1:] == ["all"]:
            chosen = list(objs)
        else:
            try:
                chosen = [int(x.lstrip("#f")) for x in parts[1:]]
            except ValueError:
                return "Use: send all | send 2 | send 2 3", None
            missing = [n for n in chosen if n not in objs]
            if missing:
                return ("No %s in the last search '%s' (it has %s)." % (
                    ", ".join("#%d" % n for n in missing), last["phrase"],
                    ", ".join("#%d" % n for n in sorted(objs)) or "nothing")), None
        if not chosen:
            return "Use: send all | send 2 | send 2 3", None
        self.sent.update({n: objs[n] for n in chosen})
        msg = dict(last, objects=[self.sent[n] for n in sorted(self.sent)])
        return ("Sent to YOLO: %s (from '%s'). In the YOLO panel: 'list', 'go F%d'." % (
            ", ".join("F%d %s" % (n, objs[n]["name"]) for n in chosen), last["phrase"], chosen[0])), json.dumps(msg)
