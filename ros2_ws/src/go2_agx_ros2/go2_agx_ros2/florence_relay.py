#!/usr/bin/env python3
"""florence_relay (ROS 2 port of go2_agx/agx/florence_cmd_relay.py). Foxglove/supervisor <-> Florence-2 service.

  /florence/command (String): "chair", "far chair", "describe 2", "show", "check chair", "all",
                              "send on|off|all|N ..", "clean"
  /florence/result (String, latched): "> <cmd>\\nworking ..." then "> <cmd>\\n<answer>"
  /florence/objects_3d (String JSON, latched): after every numbered search (auto mode), each object with its lidar
      distance (depth image closest to the photo, 20th percentile in the box) and its camera-frame point.
The model is the ROS-free HTTP service florence_service.py (param florence_url, default http://127.0.0.1:8740).
"frame" in /florence/objects_3d is the camera_frame parameter (default camera_link, as ROS 1).
Intrinsics: params fx.. > calib_file (Odin1 calib.yaml) > camera_info_topic (ROS 1: /calib.yaml only).
"""
import collections
import json
import threading
import urllib.parse
import urllib.request

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from .logic import florence as F
from .rosutil import (LATCHED, RELIABLE_10, SENSOR, declare_intrinsics, depth_to_m, k_from_camera_info,
                      load_intrinsics, stamp_sec)


class FlorenceRelay(Node):
    def __init__(self):
        super().__init__("florence_cmd_relay")
        self.url = self.declare_parameter("florence_url", "http://127.0.0.1:8740").value.rstrip("/")
        self.frame = self.declare_parameter("camera_frame", "camera_link").value
        depth_topic = self.declare_parameter("depth_topic", "/odin1/depth_img_competetion").value
        declare_intrinsics(self)
        self.K, src = load_intrinsics(self, self.get_logger(), fallback_default=False)
        if self.K is None:
            self.get_logger().warn("florence relay: no intrinsics yet (%s): no 3D positions until CameraInfo" % src)
        cb = ReentrantCallbackGroup()
        cinfo = self.get_parameter("camera_info_topic").value
        if cinfo:
            self.create_subscription(CameraInfo, cinfo, self._on_info, SENSOR, callback_group=cb)
        self.pub = self.create_publisher(String, "/florence/result", LATCHED)
        self.obj_pub = self.create_publisher(String, "/florence/objects_3d", LATCHED)
        self.busy = threading.Lock()
        self.state = F.SendState()
        self.depth_buf = collections.deque(maxlen=25)   # (stamp_s, msg): ~2.5 s at 10 Hz
        self.yolo_names = set()
        self.create_subscription(Image, depth_topic, lambda m: self.depth_buf.append((stamp_sec(m.header.stamp), m)),
                                 SENSOR, callback_group=cb)
        self.create_subscription(String, "/yolo_class_names", self._on_names, LATCHED, callback_group=cb)
        self.create_subscription(String, "/florence/command", self._on_cmd, RELIABLE_10, callback_group=cb)
        self.say(F.READY)

    def say(self, text):
        self.pub.publish(String(data=text))

    def _on_info(self, msg):
        if self.K is None and msg.k[0] > 0:
            self.K = k_from_camera_info(msg)
            self.get_logger().info("florence relay: intrinsics from CameraInfo")

    def _on_names(self, m):
        try:
            self.yolo_names.update(v.lower() for v in json.loads(m.data).values())
        except Exception:  # noqa: BLE001
            pass

    def _on_cmd(self, m):
        threading.Thread(target=self.work, args=((m.data or "").strip(),), daemon=True).start()

    def depth_at(self, stamp, snap=()):
        items = {id(m): (st, m) for st, m in list(snap) + list(self.depth_buf)}.values()
        items = sorted(items, key=lambda it: it[0])
        if not items:
            return None, None
        st, m = items[-1] if stamp <= 0 else min(items, key=lambda it: abs(it[0] - stamp))
        return depth_to_m(m), st

    def publish_3d(self, snap=()):
        if self.K is None:
            return "\n(3D: no calibration, objects not saved on the map)"
        last = json.loads(urllib.request.urlopen(self.url + "/last", timeout=5).read())
        stamp = (last.get("stamp_ns") or 0) / 1e9
        depth, dst = self.depth_at(stamp, snap)
        if depth is None:
            return "\n(3D: no lidar depth image yet: start_depth_agx.sh)"
        if depth.shape[1] != last.get("width") or depth.shape[0] != last.get("height"):
            return "\n(3D: depth %dx%d does not match the photo %sx%s)" % (depth.shape[1], depth.shape[0],
                                                                          last.get("width"), last.get("height"))
        msg, lines, stamp = F.build_objects_3d(last, depth, dst, self.frame, self.K)
        out = self.state.searched(msg)
        if out is not None:
            self.obj_pub.publish(String(data=out))
        label = (last.get("phrase") or "").strip().lower()
        return F.distances_text(msg["objects"], lines, stamp, dst, self.state.auto, label, self.yolo_names)

    def work(self, q):
        if F.is_send_command(q):
            reply, out = self.state.command(q)
            if out is not None:
                self.obj_pub.publish(String(data=out))
            self.say("> %s\n%s" % (q, reply))
            return
        if not self.busy.acquire(blocking=False):
            self.say(F.BUSY)
            return
        try:
            snap = list(self.depth_buf)
            self.say("> %s\nworking ..." % q)
            try:
                text = urllib.request.urlopen(self.url + "/run?" + urllib.parse.urlencode({"q": q}),
                                              timeout=120).read().decode("utf-8")
            except Exception as e:  # noqa: BLE001
                self.say("> %s\n%s" % (q, "Florence-2 service not reachable (%s). Start the Florence-2 service "
                                          "(florence_service.py, %s)" % (e, self.url)))
                return
            if F.is_numbered_search(q, text):
                try:
                    text += self.publish_3d(snap)
                except Exception as e:  # noqa: BLE001
                    text += "\n(3D failed: %s)" % e
            self.say("> %s\n%s" % (q, text))
        finally:
            self.busy.release()


def main(args=None):
    rclpy.init(args=args)
    node = FlorenceRelay()
    ex = MultiThreadedExecutor(num_threads=3)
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
