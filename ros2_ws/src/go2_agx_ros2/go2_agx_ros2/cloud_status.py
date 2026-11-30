#!/usr/bin/env python3
"""cloud_status (ROS 2 port of go2_agx/cloud/cloud_publisher.py). JSON strings for the supervisor and the cloud.

  /cloud_gateway/telemetry (String)          odin.pose.v1 (2 Hz), odin.detections.yolo.v1
  /cloud_gateway/status    (String, latched) odin.status.v1 (map + mission + stack health)
  /cloud_gateway/events    (String)          odin.detections.florence.v1
Same envelope and payloads as ROS 1 (go2_agx/cloud/schemas). Like ROS 1 there is no AWS code here: the Pulse
cloud_gateway (a separate program, not part of this package) forwards these strings to MQTT. Nothing leaves
the machine unless that gateway runs; the supervisor reads the topics through rosbridge.
Settings: a YAML file (param config, same layout as go2_agx/cloud/config/cloud_publisher.yaml).
The map name: param map_name > env ONS2_MAP > parameter map_name_param of node map_name_node (default
/map_server yaml_filename, basename without extension) > "unknown".
"""
import array
import copy
import hashlib
import json
import math
import os
import threading
import time
import uuid

import rclpy
import tf2_ros
import yaml
from nav_msgs.msg import OccupancyGrid, Odometry
from rcl_interfaces.srv import GetParameters
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from vision_msgs.msg import Detection3DArray

from .logic import cloud as L
from .rosutil import LATCHED, RELIABLE_1, RELIABLE_10, SENSOR, stamp_sec

try:
    from nav_interfaces.msg import MissionStatus
except ImportError:  # ONS2 workspace not sourced
    MissionStatus = None

DEFAULTS = {
    "identity": {"robot_id": "unitree-go2-sim-000", "env": "dev", "fleet": "madeira-lab",
                 "source": "odin_cloud_publisher", "schema_version": "1.0.0"},
    "map_name": "",
    "map_name_node": "/map_server",
    "map_name_param": "yaml_filename",
    "base_frame": "odin1_base_link",
    "map_frame": "map",
    "camera_frame": "camera_link",
    "tf_max_age_s": 1.0,
    "rates_hz": {"pose": 2.0, "yolo_max": 2.0, "yolo_refresh_s": 10.0, "status_refresh_s": 10.0,
                 "nav_active_refresh_s": 2.0, "min_status_interval_s": 1.0},
    "max_objects": 50,
    "topics": {"odometry": "/odin1/odometry", "map": "/map", "nav_status": "/waypoint_manager/status",
               "yolo_3d": "/yolo_detections_3d", "yolo_names": "/yolo_class_names", "florence": "/florence/objects_3d"},
    "out": {"telemetry": "/cloud_gateway/telemetry", "status": "/cloud_gateway/status",
            "events": "/cloud_gateway/events"},
}


def merge(base, over):
    out = copy.deepcopy(base)
    for k, v in (over or {}).items():
        out[k] = merge(base[k], v) if isinstance(v, dict) and isinstance(base.get(k), dict) else v
    return out


class CloudStatus(Node):
    def __init__(self):
        super().__init__("cloud_publisher")
        path = self.declare_parameter("config", "").value
        cfg = copy.deepcopy(DEFAULTS)
        if path:
            with open(path) as f:
                cfg = merge(cfg, yaml.safe_load(f) or {})
        for key in ("robot_id", "env", "fleet"):
            v = self.declare_parameter(key, "").value
            if v:
                cfg["identity"][key] = v
        mn = self.declare_parameter("map_name", "").value
        if mn:
            cfg["map_name"] = mn
        self.cfg = cfg
        self.t0 = time.time()
        self.lock = threading.Lock()
        self.seq, self.last_seen, self.yolo_stamps = {}, {}, []
        self.class_names, self.speed = {}, 0.0
        self.tf_stamp, self.tf_changed = None, 0.0
        self.last = {"pose": 0.0, "yolo": 0.0, "status": 0.0}
        self.map_sha = self.nav_sig = self.yolo_sig = None
        self.map_part = self.nav_part = None
        self.status_dirty = False
        self.map_name = cfg.get("map_name") or os.environ.get("ONS2_MAP") or "unknown"
        self._param_fut = None
        self._param_next = 0.0

        self.tfbuf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.tfbuf, self)
        cb = ReentrantCallbackGroup()
        out = cfg["out"]
        self.pub = {"telemetry": self.create_publisher(String, out["telemetry"], RELIABLE_10),
                    "status": self.create_publisher(String, out["status"], LATCHED),
                    "events": self.create_publisher(String, out["events"], RELIABLE_10)}
        t = cfg["topics"]
        self.create_subscription(Odometry, t["odometry"], self.on_odom, SENSOR, callback_group=cb)
        self.create_subscription(OccupancyGrid, t["map"], self.on_map, LATCHED, callback_group=cb)
        if MissionStatus is not None:
            self.create_subscription(MissionStatus, t["nav_status"], self.on_nav, RELIABLE_1, callback_group=cb)
        else:
            self.get_logger().warn("nav_interfaces not found: nav part of odin.status.v1 stays null")
        self.create_subscription(String, t["yolo_names"], self.on_names, LATCHED, callback_group=cb)
        self.create_subscription(Detection3DArray, t["yolo_3d"], self.on_yolo, RELIABLE_1, callback_group=cb)
        self.create_subscription(String, t["florence"], self.on_florence, LATCHED, callback_group=cb)
        node = cfg.get("map_name_node") or ""
        self.param_cli = (self.create_client(GetParameters, node.rstrip("/") + "/get_parameters", callback_group=cb)
                          if node else None)
        self.create_timer(0.05, self.tick, callback_group=cb)
        self.get_logger().info("cloud_status: robot_id %s, map %s" % (cfg["identity"]["robot_id"], self.map_name))

    # ---- helpers
    def send(self, channel, kind, body):
        now = time.time()
        with self.lock:
            n = self.seq.get(kind, 0)
            self.seq[kind] = n + 1
        payload = {"kind": kind, "seq": n, "t_robot": round(now, 3)}
        payload.update(body)
        msg = L.envelope(self.cfg["identity"], payload, now, str(uuid.uuid4()))
        self.pub[channel].publish(String(data=L.dumps(msg)))

    def resolve_map_name(self):
        """ROS 1 read the global parameter /map_planner/map_file_name. ROS 2 has no global parameters: ask the
        map server's yaml_filename (non-blocking, retried every 5 s while the name is unknown; a call that got
        no answer is dropped, so a map server that died mid-call does not block the retries)."""
        if self.map_name != "unknown" or self.param_cli is None:
            return
        now = time.time()
        if now < self._param_next or not self.param_cli.service_is_ready():
            return
        self._param_next = now + 5.0
        if self._param_fut is not None and not self._param_fut.done():
            try:
                self.param_cli.remove_pending_request(self._param_fut)
            except Exception:  # noqa: BLE001
                pass
        fut = self._param_fut = self.param_cli.call_async(GetParameters.Request(names=[self.cfg["map_name_param"]]))

        def done(f):
            try:
                v = f.result().values[0].string_value
            except Exception:  # noqa: BLE001
                return
            if v:
                self.map_name = os.path.splitext(os.path.basename(v))[0]
        fut.add_done_callback(done)

    def seen(self, name):
        self.last_seen[name] = time.time()

    def due(self, key, period):
        now = time.time()
        if period > 0 and now - self.last[key] >= period:
            self.last[key] = now
            return True
        return False

    def cam_to_map_tf(self):
        try:
            return self.tfbuf.lookup_transform(self.cfg["map_frame"], self.cfg["camera_frame"], Time()).transform
        except Exception:  # noqa: BLE001
            return None

    # ---- subscribers
    def on_odom(self, m):
        self.seen("odometry")
        v = m.twist.twist.linear
        self.speed = math.hypot(v.x, v.y)

    def on_map(self, m):
        self.seen("map")
        self.resolve_map_name()
        sha = hashlib.sha256(array.array("b", m.data).tobytes()).hexdigest()
        o = m.info.origin
        self.map_part = L.map_part(self.map_name, m.info.resolution, o.position.x, o.position.y,
                                   L.yaw_of(o.orientation), m.info.width, m.info.height, sha,
                                   os.environ.get("ODIN_RELOC_MAP"))
        if sha != self.map_sha:
            self.map_sha = sha
            self.status_dirty = True

    def on_nav(self, m):
        self.seen("nav_status")
        self.nav_part = L.nav_part(m)
        sig = (m.state, m.mission_id, m.current_waypoint_idx)
        if sig != self.nav_sig:
            self.nav_sig = sig
            self.status_dirty = True

    def on_names(self, m):
        try:
            self.class_names = L.parse_class_names(m.data)
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn("bad /yolo_class_names: %s" % e, throttle_duration_sec=30.0)

    def on_yolo(self, m):
        self.seen("yolo")
        now = time.time()
        self.yolo_stamps = [s for s in self.yolo_stamps if now - s < 5.0] + [now]
        rates = self.cfg["rates_hz"]
        if rates["yolo_max"] <= 0:
            return
        tf_cam = self.cam_to_map_tf()
        objects = []
        for d in m.detections[: self.cfg["max_objects"]]:
            if not d.results:
                continue
            h = d.results[0].hypothesis
            try:
                cid = int(h.class_id)
            except ValueError:
                cid = -1
            p = d.bbox.center.position
            objects.append(L.yolo_object(self.class_names.get(cid, str(h.class_id)), float(h.score), p.x, p.y, p.z,
                                         L.apply_tf(tf_cam, p.x, p.y, p.z) if tf_cam else None))
        sig = L.yolo_signature(objects)
        period = 1.0 / rates["yolo_max"]
        refresh = rates.get("yolo_refresh_s", 10.0)
        changed = sig != self.yolo_sig and now - self.last["yolo"] >= period
        if changed or (refresh > 0 and now - self.last["yolo"] >= refresh):
            self.yolo_sig = sig
            self.last["yolo"] = now
            self.send("telemetry", "odin.detections.yolo.v1",
                      {"image_stamp": round(stamp_sec(m.header.stamp), 3), "objects": objects})

    def on_florence(self, m):
        self.seen("florence")
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        if time.time() - self.t0 < 2.0:
            return  # the latched message from an earlier search arrives right at start
        body = L.florence_event(d, self.cfg["max_objects"])
        if body is not None:
            self.send("events", "odin.detections.florence.v1", body)

    # ---- periodic
    def pose(self):
        c = self.cfg
        self.resolve_map_name()
        tf = age = None
        try:
            tr = self.tfbuf.lookup_transform(c["map_frame"], c["base_frame"], Time())
            stamp = stamp_sec(tr.header.stamp)
            if stamp != self.tf_stamp:   # age = time since the TF last changed, on our clock
                self.tf_stamp, self.tf_changed = stamp, time.time()
            age = time.time() - self.tf_changed
            t = tr.transform
            tf = (t.translation.x, t.translation.y, L.yaw_of(t.rotation))
            self.seen("tf_map")
        except Exception:  # noqa: BLE001
            pass
        self.send("telemetry", "odin.pose.v1", L.pose_body(self.map_name, self.speed, tf, age, c["tf_max_age_s"]))

    def send_status(self):
        self.resolve_map_name()
        if self.map_part:
            self.map_part["name"] = self.map_name
        self.status_dirty = False
        self.last["status"] = time.time()
        images = dict(kv.split("=", 1) for kv in os.environ.get("STACK_IMAGES", "").split(",") if "=" in kv)
        stack = L.stack_part(time.time(), self.last_seen, self.yolo_stamps, images, os.environ.get("STACK_COMMIT"))
        self.send("status", "odin.status.v1", {"map": self.map_part, "nav": self.nav_part, "stack": stack})

    def tick(self):
        r = self.cfg["rates_hz"]
        if r["pose"] > 0 and self.due("pose", 1.0 / r["pose"]):
            self.pose()
        navigating = self.nav_part is not None and self.nav_part["state"] == "NAVIGATING"
        if L.status_due(time.time() - self.last["status"], navigating, self.status_dirty, r):
            self.send_status()
        if self.yolo_sig not in (None, ()) and time.time() - self.last_seen.get("yolo", 0) > 1.5:
            self.yolo_sig = ()
            self.send("telemetry", "odin.detections.yolo.v1", {"objects": []})


def main(args=None):
    rclpy.init(args=args)
    node = CloudStatus()
    ex = MultiThreadedExecutor(num_threads=2)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    except Exception:  # noqa: BLE001
        if rclpy.ok():
            raise  # a real error: traceback and exit code 1 (only an error during shutdown is swallowed)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
