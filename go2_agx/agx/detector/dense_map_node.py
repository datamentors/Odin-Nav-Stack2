#!/usr/bin/env python3
"""Dense semantic map node (ROS 1 Noetic, Python 3.8; runs in the container odin-agx next to the camera, as
detector_node.py): sends a keyframe every KEYFRAME_S s to the GPU dense map service (dense_map_service.py, RayFronts)
and publishes its answers in the cells of /map. See DENSE_MAP.md next to this file.
In:   /odin1/image/undistorted, /odin1/depth_img_competetion   the camera image and its lidar depth image
      TF map <- camera_link at the image's stamp
      /map                         nav_msgs/OccupancyGrid (map_server): the cells of the semantic grid
      /map/semantic/query          std_msgs/String: a text ("suitcase", "a wooden floor")
      /map/semantic/command        std_msgs/String: "save" (to ~save_dir) | "clear"
Out:  /map/semantic/relevancy      nav_msgs/OccupancyGrid (latched), /map's info: the last query's relevancy per cell
                                   (0-100, -1 never seen); overlays /map in RViz / Foxglove
      /map/semantic/query/result   std_msgs/String JSON {"text", "goal": [x, y] map | null, "best", "relevant_cells"}
Params: ~save_dir  folder for "save", as the service sees it (empty = not saved): <save_dir>/<YYYYmmdd_HHMMSS>/
"""
import base64
import collections
import json
import os
import threading
import time

import numpy as np
import rospy
import tf2_ros
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import Image
from std_msgs.msg import String

from perception_core import geometry as G
from perception_core.service import Service

SERVICE_URL = "http://127.0.0.1:8760"   # dense_map_service.py
RGB_TOPIC, DEPTH_TOPIC = "/odin1/image/undistorted", "/odin1/depth_img_competetion"
MAP_FRAME, CAMERA_FRAME, CALIB_FILE = "map", "camera_link", "/calib.yaml"
KEYFRAME_S = 0.5        # one frame mapped every 0.5 s (~40 ms each on the GPU)


class DenseMapNode:
    def __init__(self):
        self.svc = Service(SERVICE_URL)
        k = G.load_intrinsics(CALIB_FILE)
        self.k_header = ",".join("%.6f" % k[n] for n in ("fx", "fy", "cx", "cy", "skew"))
        self.save_dir = str(rospy.get_param("~save_dir", "")).strip()
        self.tf = tf2_ros.Buffer(rospy.Duration(10.0))
        tf2_ros.TransformListener(self.tf)
        self.map_info, self.last_key = None, 0.0
        self.depth = collections.deque(maxlen=5)    # (stamp s, msg): the lidar depth images of the last ~0.5 s
        self.busy = threading.Lock()
        self.pub_rel = rospy.Publisher("/map/semantic/relevancy", OccupancyGrid, queue_size=1, latch=True)
        self.pub_result = rospy.Publisher("/map/semantic/query/result", String, queue_size=5)
        rospy.Subscriber("/map", OccupancyGrid, self._on_map, queue_size=1)
        rospy.Subscriber(DEPTH_TOPIC, Image, lambda m: self.depth.append((m.header.stamp.to_sec(), m)),
                         queue_size=2, buff_size=2 ** 25)
        rospy.Subscriber(RGB_TOPIC, Image, self._on_image, queue_size=1, buff_size=2 ** 24)
        rospy.Subscriber("/map/semantic/query", String, lambda m: self._in_thread(self._query, m.data.strip()))
        rospy.Subscriber("/map/semantic/command", String, lambda m: self._in_thread(self._command, m.data.strip()))
        rospy.loginfo("[dense_map] initialized with service %s" % SERVICE_URL)

    @staticmethod
    def _in_thread(fn, *a):
        threading.Thread(target=fn, args=a, daemon=True).start()

    def _on_map(self, m):
        i = self.map_info = m.info
        try:
            self.svc.post_json("/map", {"origin": [i.origin.position.x, i.origin.position.y],
                                        "resolution": i.resolution, "width": i.width, "height": i.height})
        except Exception as e:
            rospy.logwarn("[dense_map] /map not sent to the service: %s" % e)

    def _on_image(self, m):
        stamp = m.header.stamp.to_sec()
        if stamp - self.last_key < KEYFRAME_S:
            return
        d = G.nearest(self.depth, stamp)
        if d is None or abs(d[0] - stamp) > 0.05 or not self.busy.acquire(False):
            return
        self.last_key = stamp
        self._in_thread(self._send_frame, m, d[1])

    def _send_frame(self, img, depth):
        try:
            t = self.tf.lookup_transform(MAP_FRAME, img.header.frame_id or CAMERA_FRAME, img.header.stamp,
                                         rospy.Duration(0.2)).transform
            d = np.frombuffer(depth.data, np.float32 if depth.encoding == "32FC1" else np.uint16)
            d = (d.astype(np.float32) * G.units_of(depth.encoding)).tobytes()
            pose = (t.translation.x, t.translation.y, t.translation.z, t.rotation.x, t.rotation.y, t.rotation.z,
                    t.rotation.w)
            self.svc.post("/frame", bytes(img.data) + d, {"X-Shape": "%d,%d" % (img.height, img.width),
                                                          "X-Pose": ",".join("%.6f" % v for v in pose),
                                                          "X-K": self.k_header}, timeout=10)
        except Exception as e:
            rospy.logwarn_throttle(10, "[dense_map] frame not mapped: %s" % e)
        finally:
            self.busy.release()

    def _query(self, text):
        if not text:
            return
        try:
            r = self.svc.post_json("/query", {"text": text}, timeout=30)
        except Exception as e:
            rospy.logwarn("[dense_map] query '%s' failed: %s" % (text, e))
            self.pub_result.publish(String(data=json.dumps({"text": text, "goal": None, "error": str(e)})))
            return
        data = np.frombuffer(base64.b64decode(r.pop("data")), np.int8)
        if self.map_info is not None:
            g = OccupancyGrid()
            g.header.frame_id, g.header.stamp, g.info = MAP_FRAME, rospy.Time.now(), self.map_info
            g.data = data.tolist()
            self.pub_rel.publish(g)
        self.pub_result.publish(String(data=json.dumps(r)))
        rospy.loginfo("[dense_map] '%s': goal %s, best %.2f" % (text, r["goal"], r["best"]))

    def _command(self, cmd):
        try:
            if cmd == "clear":
                self.svc.post_json("/clear", {})
            elif cmd == "save" and self.save_dir:
                d = os.path.join(os.path.expanduser(self.save_dir), time.strftime("%Y%m%d_%H%M%S"))
                rospy.loginfo("[dense_map] saved: %s" % self.svc.post_json("/save", {"dir": d}, timeout=60)["files"])
            elif cmd == "save":
                rospy.logwarn("[dense_map] save: no ~save_dir")
        except Exception as e:
            rospy.logwarn("[dense_map] %s failed: %s" % (cmd, e))


if __name__ == "__main__":
    rospy.init_node("dense_map")
    DenseMapNode()
    rospy.spin()
