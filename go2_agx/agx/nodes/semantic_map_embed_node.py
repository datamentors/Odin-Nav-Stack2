#!/usr/bin/env python3
"""Dense (embedding) semantic map node (ROS 1 Noetic, Python 3.8; container odin-agx next to the camera, as
detector_node.py): a keyframe every KEYFRAME_S s, reduced here (the image at the encoder's size, the lidar depth 4x
smaller, ~1 MB instead of ~14 MB), to the GPU service (services/semantic_map_embed_service.py, RayFronts), and its
answers in the cells of /map. docs/SEMANTIC_MAP_EMBED.md.
In:   the Odin1 camera image and lidar depth image (perception_core.geometry.RGB_TOPIC, DEPTH_TOPIC)
      TF map <- camera_link at the image's stamp
      /map                              nav_msgs/OccupancyGrid (map_server): the cells of the semantic grid
      /map/semantic/embed/query         std_msgs/String: a text ("suitcase", "a wooden floor")
      /map/semantic/embed/command       std_msgs/String: "save" | "clear"
Out:  /map/semantic/embed/relevancy     nav_msgs/OccupancyGrid (latched), /map's info: the last query's relevancy per
                                        cell (0-100, -1 never seen); overlays /map in RViz / Foxglove
      /map/semantic/embed/query/result  std_msgs/String JSON {"text", "goal": [x, y] map | null, "best",
                                        "relevant_cells"}
Params: ~save_dir  folder for the saved map, as the service sees it (empty = not saved): each run saves to
                   <save_dir>/<YYYYmmdd_HHMMSS>/ (semantic_grid.npz, dense_map.pt) on "save" and at shutdown
"""
import base64
import collections
import json
import os
import threading
import time

import cv2
import numpy as np
import rospy
import tf2_ros
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import Image
from std_msgs.msg import String

from perception_core import geometry as G
from perception_core.semantic_grid import DEPTH_STRIDE, ENCODER_SIZE, MAX_DEPTH
from perception_core.service import Service

KEYFRAME_S = 0.5        # one keyframe mapped every 0.5 s (~40 ms each on the GPU)
NS = "/map/semantic/embed"


class SemanticMapEmbedNode:
    def __init__(self):
        self.svc = Service("semantic_map_embed")
        self.K = G.load_intrinsics()
        save_dir = str(rospy.get_param("~save_dir", "")).strip()
        self.run_dir = os.path.join(os.path.expanduser(save_dir), time.strftime("%Y%m%d_%H%M%S")) if save_dir else None
        self.tf = tf2_ros.Buffer(rospy.Duration(10.0))
        tf2_ros.TransformListener(self.tf)
        self.map_info, self.last_key, self.k_header = None, 0.0, None
        self.depth = collections.deque(maxlen=5)    # (stamp s, msg): the lidar depth images of the last ~0.5 s
        self.busy = threading.Lock()
        self.pub_rel = rospy.Publisher(NS + "/relevancy", OccupancyGrid, queue_size=1, latch=True)
        self.pub_result = rospy.Publisher(NS + "/query/result", String, queue_size=5)
        rospy.Subscriber("/map", OccupancyGrid, self._on_map, queue_size=1)
        rospy.Subscriber(G.DEPTH_TOPIC, Image, self._on_depth, queue_size=2, buff_size=2 ** 25)
        rospy.Subscriber(G.RGB_TOPIC, Image, self._on_image, queue_size=1, buff_size=2 ** 24)
        rospy.Subscriber(NS + "/query", String, lambda m: self._in_thread(self._query, m.data.strip()))
        rospy.Subscriber(NS + "/command", String, lambda m: self._in_thread(self._command, m.data.strip().lower()))
        rospy.on_shutdown(self._save)
        rospy.loginfo("[semantic_map_embed] initialized with service %s" % self.svc.url)

    @staticmethod
    def _in_thread(fn, *a):
        threading.Thread(target=fn, args=a, daemon=True).start()

    def _on_depth(self, m):
        self.depth.append((m.header.stamp.to_sec(), m))

    def _on_map(self, m):
        i = self.map_info = m.info
        try:
            self.svc.post_json("/map", {"origin": [i.origin.position.x, i.origin.position.y],
                                        "resolution": i.resolution, "width": i.width, "height": i.height})
        except Exception as e:
            rospy.logwarn("[semantic_map_embed] /map not sent to the service: %s" % e)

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
            t = self.tf.lookup_transform(G.MAP_FRAME, img.header.frame_id or G.CAMERA_FRAME, img.header.stamp,
                                         rospy.Duration(0.2)).transform
            bgr = np.frombuffer(img.data, np.uint8).reshape(img.height, img.width, 3)
            bgr = cv2.resize(bgr, (ENCODER_SIZE[1], ENCODER_SIZE[0]), interpolation=cv2.INTER_AREA)
            d = np.frombuffer(depth.data, np.float32 if depth.encoding == "32FC1" else np.uint16)
            d = d.reshape(depth.height, depth.width).astype(np.float32) * G.units_of(depth.encoding)
            d = G.reduce_depth(d, DEPTH_STRIDE, MAX_DEPTH)
            if self.k_header is None:   # the intrinsics of the reduced depth image (fixed: the sizes are)
                k = G.scale_intrinsics(self.K, d.shape[1] / float(depth.width), d.shape[0] / float(depth.height))
                self.k_header = ",".join("%.6f" % k[n] for n in ("fx", "fy", "cx", "cy", "skew"))
            pose = (t.translation.x, t.translation.y, t.translation.z, t.rotation.x, t.rotation.y, t.rotation.z,
                    t.rotation.w)
            self.svc.post("/frame", bgr.tobytes() + d.astype(np.float16).tobytes(), {
                "X-Shape": "%d,%d" % bgr.shape[:2], "X-Depth": "%d,%d" % d.shape,
                "X-Pose": ",".join("%.6f" % v for v in pose), "X-K": self.k_header}, timeout=10)
        except Exception as e:
            rospy.logwarn_throttle(10, "[semantic_map_embed] keyframe not mapped: %s" % e)
        finally:
            self.busy.release()

    def _query(self, text):
        if not text:
            return
        try:
            r = self.svc.post_json("/query", {"text": text}, timeout=30)
        except Exception as e:
            rospy.logwarn("[semantic_map_embed] query '%s' failed: %s" % (text, e))
            self.pub_result.publish(String(data=json.dumps({"text": text, "goal": None, "error": str(e)})))
            return
        data = np.frombuffer(base64.b64decode(r.pop("data")), np.int8)
        if self.map_info is not None:
            g = OccupancyGrid()
            g.header.frame_id, g.header.stamp, g.info = G.MAP_FRAME, rospy.Time.now(), self.map_info
            g.data = data.tolist()
            self.pub_rel.publish(g)
        self.pub_result.publish(String(data=json.dumps(r)))
        rospy.loginfo("[semantic_map_embed] '%s': goal %s, best %.2f" % (text, r["goal"], r["best"]))

    def _save(self):
        if not self.run_dir:
            rospy.logwarn("[semantic_map_embed] save: no ~save_dir")
            return
        try:
            files = self.svc.post_json("/save", {"dir": self.run_dir}, timeout=60)["files"]
            rospy.loginfo("[semantic_map_embed] saved: %s" % files)
        except Exception as e:
            rospy.logwarn("[semantic_map_embed] save failed: %s" % e)

    def _command(self, cmd):
        if cmd == "save":
            self._save()
        elif cmd == "clear":
            try:
                self.svc.post_json("/clear", {})
            except Exception as e:
                rospy.logwarn("[semantic_map_embed] clear failed: %s" % e)


if __name__ == "__main__":
    rospy.init_node("semantic_map_embed")
    SemanticMapEmbedNode()
    rospy.spin()
