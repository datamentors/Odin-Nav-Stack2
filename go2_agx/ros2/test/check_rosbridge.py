#!/usr/bin/env python3
"""End-to-end check of go2_agx_ros2 THROUGH ROSBRIDGE, the way the supervisor talks to the stack.

Needs: rosbridge :9090, the four go2_agx_ros2 nodes, stubs/ (fake :8750 and :8740, stub_nav, synth_sensors),
the Odin-perception frame server :8730. Writes the first message of every topic and every service response,
exactly as rosbridge delivers them, to <out>/rosbridge_shapes.json. Exit code 0 = all checks passed.
"""
import json
import os
import re
import sys
import threading
import time
import urllib.request

import websocket  # python3-websocket (websocket-client)

OUT = sys.argv[1] if len(sys.argv) > 1 else "/out"
# the supervisor's parsers (dm-voice_robot_demo go2-voice-scripts/go2_stack.py)
_ROW = re.compile(r"^\s*(\d+)\s+(.+?)\s+(\d\.\d\d)\s+(\d+\.\d\d) m\s+(.+?)\s*$")
_FLO_ROW = re.compile(r"^\s*(F\d+)\s+(.+?)\s+(\d+\.\d\d) m\s+(.+?)\s*$")
_FOLLOW = re.compile(r"^> follow (.+?): (\d+(?:\.\d+)?) m, ([+-]?\d+) deg - (.*)$")

TOPICS = {
    "/yolo/console": "std_msgs/msg/String",
    "/yolo_detections_3d": "vision_msgs/msg/Detection3DArray",
    "/yolo_detections": "vision_msgs/msg/Detection2DArray",
    "/yolo_class_names": "std_msgs/msg/String",
    "/florence/result": "std_msgs/msg/String",
    "/florence/objects_3d": "std_msgs/msg/String",
    "/cloud_gateway/telemetry": "std_msgs/msg/String",
    "/cloud_gateway/status": "std_msgs/msg/String",
    "/cloud_gateway/events": "std_msgs/msg/String",
    "/waypoint_manager/status": "nav_interfaces/msg/MissionStatus",
    "/waypoint_manager/dynamic_goal": "geometry_msgs/msg/PoseStamped",
    "/move_base_simple/goal": "geometry_msgs/msg/PoseStamped",
    "/stub/calls": "std_msgs/msg/String",
}


class Bridge:
    def __init__(self, url="ws://127.0.0.1:9090"):
        for _ in range(60):
            try:
                self.ws = websocket.create_connection(url, timeout=5)
                break
            except Exception:  # noqa: BLE001
                time.sleep(1)
        else:
            raise SystemExit("FAIL rosbridge not reachable at %s" % url)
        self.cv = threading.Condition()
        self.msgs = []           # (time, topic, msg)
        self.responses = {}
        self.first = {}
        self.n = 0
        threading.Thread(target=self._rx, daemon=True).start()

    def _rx(self):
        while True:
            try:
                d = json.loads(self.ws.recv())
            except Exception:  # noqa: BLE001
                return
            with self.cv:
                if d.get("op") == "publish":
                    self.msgs.append((time.time(), d["topic"], d["msg"]))
                    self.first.setdefault(d["topic"], d["msg"])
                elif d.get("op") == "service_response":
                    self.responses[d.get("id")] = d
                self.cv.notify_all()

    def send(self, **d):
        self.ws.send(json.dumps(d))

    def subscribe(self, topic, typ):
        self.send(op="subscribe", topic=topic, type=typ, queue_length=50)

    def publish(self, topic, typ, msg):
        self.send(op="advertise", topic=topic, type=typ)
        time.sleep(0.3)
        self.send(op="publish", topic=topic, msg=msg)

    def call(self, service, args, timeout=10.0):
        self.n += 1
        cid = "c%d" % self.n
        self.send(op="call_service", service=service, args=args, id=cid)
        end = time.time() + timeout
        with self.cv:
            while cid not in self.responses and time.time() < end:
                self.cv.wait(end - time.time())
            return self.responses.get(cid)

    def wait(self, pred, timeout, since=0.0):
        end = time.time() + timeout
        with self.cv:
            while True:
                for t, topic, m in self.msgs:
                    if t >= since and pred(topic, m):
                        return m
                if time.time() >= end:
                    return None
                self.cv.wait(max(0.01, end - time.time()))


results = []


def check(name, ok, detail=""):
    results.append((name, bool(ok)))
    print("%s  %s%s" % ("PASS" if ok else "FAIL", name, ("  | " + detail) if detail else ""), flush=True)


def payload(m, kind):
    try:
        d = json.loads(m["data"])
        return d if d["payload"]["kind"] == kind else None
    except Exception:  # noqa: BLE001
        return None


def console_answer(b, cmd, since, timeout=10.0):
    return b.wait(lambda t, m: t == "/yolo/console" and m["data"].split("\n", 1)[0].strip() == "> " + cmd,
                  timeout, since)


def main():
    os.makedirs(OUT, exist_ok=True)
    b = Bridge()
    for topic, typ in TOPICS.items():
        b.subscribe(topic, typ)
    shapes = {"topics": {}, "services": {}}

    # 1. inputs flowing: detections from the synthetic image + depth, pose from odometry + TF
    d3 = b.wait(lambda t, m: t == "/yolo_detections_3d" and m["detections"], 40)
    check("/yolo_detections_3d published from synthetic image+depth", d3 is not None)
    if d3:
        det = d3["detections"][0]
        p = det["bbox"]["center"]["position"]
        hyp = det["results"][0]["hypothesis"]
        check("3D detection = person 2.0 m ahead (class_id '0', z ~2.0)",
              hyp["class_id"] == "0" and abs(p["z"] - 2.0) < 0.05 and len(d3["detections"]) == 1,
              "class_id=%r score=%.2f x=%.3f y=%.3f z=%.3f frame=%r" % (hyp["class_id"], hyp["score"], p["x"],
                                                                      p["y"], p["z"], d3["header"]["frame_id"]))
    d2 = b.wait(lambda t, m: t == "/yolo_detections" and m["detections"], 10)
    check("/yolo_detections (2D) published, airplane box dropped (ignore list)",
          d2 is not None and len(d2["detections"]) == 1)
    if d2 and d3:
        check("2D and 3D messages share the image stamp",
              any(m["header"]["stamp"] == d3["header"]["stamp"] for t0, tp, m in b.msgs if tp == "/yolo_detections"))
    pose = b.wait(lambda t, m: t == "/cloud_gateway/telemetry" and payload(m, "odin.pose.v1")
                  and "x" in json.loads(m["data"])["payload"] and json.loads(m["data"])["payload"]["relocalized"], 20)
    if pose:
        pp = json.loads(pose["data"])["payload"]
        check("/cloud_gateway/telemetry odin.pose.v1 from /odin1/odometry + TF",
              abs(pp["x"] - 1.0) < 0.01 and abs(pp["y"] - 0.5) < 0.01 and abs(pp["yaw"] - 0.3) < 0.01
              and pp["relocalized"] and abs(pp["speed"] - 0.2) < 0.01, json.dumps(pp))
    else:
        check("/cloud_gateway/telemetry odin.pose.v1 from /odin1/odometry + TF", False)
    st = b.wait(lambda t, m: t == "/cloud_gateway/status" and payload(m, "odin.status.v1"), 15)
    check("/cloud_gateway/status odin.status.v1", st is not None,
          json.dumps(json.loads(st["data"])["payload"]["stack"]) if st else "")
    yo = b.wait(lambda t, m: t == "/cloud_gateway/telemetry" and payload(m, "odin.detections.yolo.v1")
                and json.loads(m["data"])["payload"]["objects"], 15)
    check("/cloud_gateway/telemetry odin.detections.yolo.v1 with map position",
          yo is not None and json.loads(yo["data"])["payload"]["objects"][0]["map_x"] is not None,
          json.dumps(json.loads(yo["data"])["payload"]["objects"]) if yo else "")

    # 2. 'list' -> same console format as ROS 1, parsed by the supervisor's regex
    t0 = time.time()
    b.publish("/yolo/command", "std_msgs/msg/String", {"data": "list"})
    ans = console_answer(b, "list", t0)
    text = ans["data"] if ans else ""
    print("---- /yolo/console answer to 'list' ----\n" + text + "\n----")
    lines = text.splitlines()
    row = _ROW.match(lines[3]) if len(lines) > 3 else None
    check("'list' console format (header lines + supervisor row regex)",
          len(lines) > 3 and lines[1] == "Objects (last frame) - use: go N | follow N | stop"
          and lines[2] == " #   Class        Conf    Dist      Direction" and row and row.group(2) == "person"
          and "--- their yolo console ---" in text)

    # 3. 'go 1' -> /map_planner/plan + /move_base_simple/goal -> mission NAVIGATING
    t0 = time.time()
    b.publish("/yolo/command", "std_msgs/msg/String", {"data": "go 1"})
    ans = console_answer(b, "go 1", t0)
    print("---- answer to 'go 1' ----\n%s\n----" % (ans["data"] if ans else None))
    plan = b.wait(lambda t, m: t == "/stub/calls" and json.loads(m["data"]).get("service") == "/map_planner/plan",
                  5, t0)
    goal = b.wait(lambda t, m: t == "/move_base_simple/goal", 5, t0)
    nav = b.wait(lambda t, m: t == "/waypoint_manager/status" and m["state"] == "NAVIGATING", 5, t0)
    check("'go 1' answered 'Going to person #1'", ans is not None and "Going to person #1" in ans["data"])
    check("'go 1' called /map_planner/plan", plan is not None, plan["data"] if plan else "")
    check("'go 1' published /move_base_simple/goal in map", goal is not None and goal["header"]["frame_id"] == "map",
          json.dumps(goal["pose"]) if goal else "")
    check("mission status NAVIGATING after 'go 1'", nav is not None)
    sup = b.wait(lambda t, m: t == "/cloud_gateway/status" and payload(m, "odin.status.v1")
                 and (json.loads(m["data"])["payload"]["nav"] or {}).get("state") == "NAVIGATING", 6, t0)
    check("odin.status.v1 nav.state NAVIGATING", sup is not None)

    # 4. 'follow 1' -> dynamic mode + follow lines; 'stop'
    t0 = time.time()
    b.publish("/yolo/command", "std_msgs/msg/String", {"data": "list"})
    console_answer(b, "list", t0)
    t0 = time.time()
    b.publish("/yolo/command", "std_msgs/msg/String", {"data": "follow 1"})
    ans = console_answer(b, "follow 1", t0)
    dyn = b.wait(lambda t, m: t == "/stub/calls" and json.loads(m["data"]).get("service") ==
                 "/waypoint_manager/set_dynamic_mode", 5, t0)
    fl = b.wait(lambda t, m: t == "/yolo/console" and _FOLLOW.match(m["data"].split("\n", 1)[0]), 6, t0)
    dg = b.wait(lambda t, m: t == "/waypoint_manager/dynamic_goal", 6, t0)
    check("'follow 1' -> set_dynamic_mode true + 'Following person #1'",
          ans is not None and "Following person #1" in ans["data"] and dyn is not None)
    check("follow loop line parsed by the supervisor regex", fl is not None, fl["data"] if fl else "")
    check("follow published /waypoint_manager/dynamic_goal", dg is not None)
    t0 = time.time()
    b.publish("/yolo/command", "std_msgs/msg/String", {"data": "stop"})
    ans = console_answer(b, "stop", t0)
    cancel = b.wait(lambda t, m: t == "/stub/calls" and json.loads(m["data"]).get("service") ==
                    "/waypoint_manager/cancel", 5, t0)
    check("'stop' answered and cancelled the mission", ans is not None and cancel is not None)

    # 5. Florence: search -> /florence/result + /florence/objects_3d -> F1 in 'list' + cloud event
    t0 = time.time()
    b.publish("/florence/command", "std_msgs/msg/String", {"data": "person"})
    res = b.wait(lambda t, m: t == "/florence/result" and m["data"].startswith("> person\n")
                 and not m["data"].endswith("working ..."), 15, t0)
    obj = b.wait(lambda t, m: t == "/florence/objects_3d" and json.loads(m["data"]).get("phrase") == "person", 5, t0)
    print("---- /florence/result ----\n%s\n----" % (res["data"] if res else None))
    check("/florence/result answer with lidar distance, 'Sent to YOLO as F1'",
          res is not None and "Sent to YOLO as F1" in res["data"] and "2.00 m" in res["data"])
    check("/florence/objects_3d person 1 at z ~2.0 in camera_link",
          obj is not None and abs(json.loads(obj["data"])["objects"][0]["z"] - 2.0) < 0.05
          and json.loads(obj["data"])["frame"] == "camera_link", obj["data"] if obj else "")
    ev = b.wait(lambda t, m: t == "/cloud_gateway/events" and payload(m, "odin.detections.florence.v1"), 5, t0)
    check("/cloud_gateway/events odin.detections.florence.v1", ev is not None)
    t0 = time.time()
    b.publish("/yolo/command", "std_msgs/msg/String", {"data": "list"})
    ans = console_answer(b, "list", t0)
    flo_rows = [_FLO_ROW.match(ln) for ln in (ans["data"].splitlines() if ans else [])]
    flo_rows = [m for m in flo_rows if m]
    print("---- 'list' with Florence ----\n%s\n----" % (ans["data"] if ans else None))
    check("'list' shows F1 person 1 (supervisor Florence regex)",
          len(flo_rows) == 1 and flo_rows[0].group(1) == "F1" and flo_rows[0].group(2) == "person 1")

    # 6. service request/response shapes through rosbridge (ROS 2 names)
    ps = {"header": {"frame_id": "map", "stamp": {"sec": 0, "nanosec": 0}},
          "pose": {"position": {"x": 2.0, "y": 0.5, "z": 0.0}, "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}}}
    for svc, args in (("/map_planner/plan", {"goal": ps, "shadow_only": True}),
                      ("/atomic_move/turn", {"angle": 10.0}),
                      ("/waypoint_manager/cancel", {}),
                      ("/waypoint_manager/set_dynamic_mode", {"data": False})):
        r = b.call(svc, args)
        shapes["services"][svc] = {"request_args": args, "response": r}
        check("rosbridge call_service %s" % svc, r is not None and r.get("result") is True,
              json.dumps(r["values"])[:300] if r else "no response")

    # 7. frame server :8730 (Odin-perception ROS 2 adapter) and its stamp = a detection stamp
    try:
        meta = json.loads(urllib.request.urlopen("http://127.0.0.1:8730/meta.json", timeout=5).read())
        r = urllib.request.urlopen("http://127.0.0.1:8730/latest.jpg", timeout=5)
        jpg = r.read()
        stamp_ns = int(r.headers.get("X-Frame-Stamp-Ns"))
        stamps = {m["header"]["stamp"]["sec"] * 10**9 + m["header"]["stamp"]["nanosec"]
                  for t0_, tp, m in b.msgs if tp == "/yolo_detections"}
        check("frame server :8730 GET /meta.json + /latest.jpg (X-Frame-Stamp-Ns)",
              meta.get("has_frame") and meta.get("width") == 1600 and jpg[:2] == b"\xff\xd8",
              "meta=%s headers=%s" % (json.dumps(meta), dict(r.headers)))
        time.sleep(1.0)
        stamps |= {m["header"]["stamp"]["sec"] * 10**9 + m["header"]["stamp"]["nanosec"]
                   for t0_, tp, m in b.msgs if tp == "/yolo_detections"}
        check("frame stamp is the stamp of a /yolo_detections message", stamp_ns in stamps)
        shapes["frame_server"] = {"meta.json": meta, "latest.jpg headers": dict(r.headers)}
    except Exception as e:  # noqa: BLE001
        check("frame server :8730", False, str(e))

    with b.cv:
        for topic, m in b.first.items():
            shapes["topics"][topic] = m
        cons = [m["data"] for t, tp, m in b.msgs if tp == "/yolo/console"]
        shapes["console_samples"] = cons[-12:]
    with open(os.path.join(OUT, "rosbridge_shapes.json"), "w") as f:
        json.dump(shapes, f, indent=1)
    failed = [n for n, ok in results if not ok]
    print("\nSUMMARY: %d passed, %d failed" % (len(results) - len(failed), len(failed)))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
