#!/usr/bin/env python3
"""object_tracker: persistent object tracks and a semantic map from the detections (YOLO and Florence-2).

  subscribes  /yolo_detections_3d (Detection3DArray, camera frame), /yolo_class_names (latched JSON),
              /florence/objects_3d (latched JSON, camera frame)
  publishes   /tracks (vision_msgs/Detection3DArray, map frame: id = the track id, class_id = the class name)
              /semantic_map/markers (visualization_msgs/MarkerArray: a box and a label per confirmed track; Foxglove 3D view)
              /semantic_map/objects (String JSON, latched, for the web app and agents):
                  {stamp, frame, objects: [{id, name, x, y, z, conf, hits, age_s, unseen_s, visible, sources}],
                   florence: {phrase, seq, stamp, objects: [{n, name, x, y, z}]}}   (florence = the last search, map frame; absent before the first)
The association and expiry rules are in logic/tracks.py. Detections are moved into the map with the TF of the
photo's time (the latest TF when that fails). Needs TF map <- camera frame (the driver's camera_link).
"""
import hashlib
import json

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose

from .logic.tracks import TrackBook, transform_point
from .rosutil import LATCHED, RELIABLE_10, stamp_sec


def class_color(name):
    h = hashlib.md5(name.encode()).digest()
    return (0.25 + h[0] / 340.0, 0.25 + h[1] / 340.0, 0.25 + h[2] / 340.0)


class ObjectTracker(Node):
    def __init__(self):
        super().__init__("object_tracker")
        p = self.declare_parameter
        self.map_frame = p("map_frame", "map").value
        self.camera_frame = p("camera_frame", "camera_link").value
        rate = float(p("rate_hz", 2.0).value)
        self.book = TrackBook(
            gate_m=float(p("gate_m", 0.8).value), dynamic_gate_m=float(p("dynamic_gate_m", 1.5).value),
            min_hits=int(p("min_hits", 3).value), ttl_s=float(p("ttl_s", 900.0).value),
            dynamic_ttl_s=float(p("dynamic_ttl_s", 8.0).value), min_conf=float(p("min_conf", 0.3).value))
        self.min_range = float(p("min_range_m", 0.3).value)
        self.max_range = float(p("max_range_m", 12.0).value)
        self.names = {}
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(String, "/yolo_class_names", self._on_names, LATCHED)
        self.create_subscription(Detection3DArray, "/yolo_detections_3d", self._on_yolo, RELIABLE_10)
        self.create_subscription(String, "/florence/objects_3d", self._on_florence, LATCHED)
        self.tracks_pub = self.create_publisher(Detection3DArray, "/tracks", 1)
        self.markers_pub = self.create_publisher(MarkerArray, "/semantic_map/markers", 1)
        self.objects_pub = self.create_publisher(String, "/semantic_map/objects", LATCHED)
        self._marker_ids = set()
        self.florence = None        # the last Florence-2 search, in the map frame
        self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info("object_tracker: %s -> %s, %d hits to confirm, gate %.1f m"
                               % (self.camera_frame, self.map_frame, self.book.min_hits, self.book.gate_m))

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _on_names(self, msg):
        try:
            self.names = {int(k): str(v) for k, v in json.loads(msg.data).items()}
        except (ValueError, TypeError) as e:
            self.get_logger().warn("class names: %s" % e)

    def _to_map(self, frame, x, y, z, stamp=None):
        """Camera-frame point -> map, with the TF of `stamp` (s) when it can be had, else the latest."""
        t = None
        if stamp:
            try:
                t = self.tf_buffer.lookup_transform(self.map_frame, frame, Time(nanoseconds=int(stamp * 1e9)),
                                                    timeout=Duration(sec=0, nanosec=50_000_000))
            except Exception:  # noqa: BLE001  extrapolation / not yet: use the latest
                t = None
        if t is None:
            t = self.tf_buffer.lookup_transform(self.map_frame, frame, Time())
        tr, r = t.transform.translation, t.transform.rotation
        return transform_point((tr.x, tr.y, tr.z), (r.x, r.y, r.z, r.w), x, y, z)

    def _in_range(self, x, z):
        return self.min_range <= (x * x + z * z) ** 0.5 <= self.max_range

    @staticmethod
    def _who(tag):
        """The detector's person Re-ID judgement ("<name or empty>|<score>") as (name, score), or None."""
        name, bar, score = (tag or "").rpartition("|")
        try:
            return (name, float(score)) if bar else None
        except ValueError:
            return None

    def _on_yolo(self, msg):
        frame = msg.header.frame_id or self.camera_frame
        stamp = stamp_sec(msg.header.stamp)
        dets = []
        for d in msg.detections:
            if not d.results:
                continue
            h = d.results[0].hypothesis
            try:
                name = self.names.get(int(h.class_id), h.class_id)
            except ValueError:
                name = h.class_id
            c = d.bbox.center.position
            if not self._in_range(c.x, c.z):
                continue
            try:
                mx, my, mz = self._to_map(frame, c.x, c.y, c.z, stamp)
            except Exception as e:  # noqa: BLE001
                self.get_logger().warn("no TF %s <- %s (%s)" % (self.map_frame, frame, e), throttle_duration_sec=10.0)
                return
            dets.append((name, mx, my, mz, float(h.score), max(d.bbox.size.x, d.bbox.size.y), self._who(d.id)))
        if dets:
            self.book.update(dets, self.now(), "yolo")

    def _on_florence(self, msg):
        try:
            d = json.loads(msg.data)
            frame = d.get("frame") or self.camera_frame
            dets, found = [], []
            for o in d.get("objects", []):
                mx, my, mz = self._to_map(frame, o["x"], o["y"], o["z"], d.get("stamp"))
                dets.append((str(o.get("label") or o["name"]), mx, my, mz, 0.8))
                found.append({"n": int(o["n"]), "name": str(o["name"]), "x": round(mx, 3), "y": round(my, 3), "z": round(mz, 3)})
            self.florence = {"phrase": str(d.get("phrase") or ""), "seq": d.get("seq"), "stamp": self.now(), "objects": found}
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn("florence objects: %s" % e, throttle_duration_sec=10.0)
            return
        if dets:
            self.book.update(dets, self.now(), "florence", weight=self.book.min_hits)

    def _tick(self):
        now = self.now()
        gone = self.book.prune(now)
        snap = self.book.snapshot(now)
        stamp = self.get_clock().now().to_msg()
        arr = Detection3DArray()
        arr.header.stamp, arr.header.frame_id = stamp, self.map_frame
        markers = MarkerArray()
        live = set()
        for o in snap:
            d = Detection3D()
            d.header = arr.header
            d.id = str(o["id"])
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id, hyp.hypothesis.score = o["name"], float(o["conf"])
            d.results.append(hyp)
            d.bbox.center.position.x, d.bbox.center.position.y, d.bbox.center.position.z = o["x"], o["y"], o["z"]
            d.bbox.center.orientation.w = 1.0
            d.bbox.size.x = d.bbox.size.y = d.bbox.size.z = max(0.1, o["size"])
            arr.detections.append(d)
            live.add(o["id"])
            r, g, b = class_color(o["name"])
            a = 0.8 if o["visible"] else 0.35
            box = Marker()
            box.header, box.ns, box.id, box.type, box.action = arr.header, "objects", o["id"], Marker.CUBE, Marker.ADD
            box.pose.position.x, box.pose.position.y, box.pose.position.z = o["x"], o["y"], o["z"]
            box.pose.orientation.w = 1.0
            box.scale.x = box.scale.y = box.scale.z = max(0.15, min(1.2, o["size"]))
            box.color.r, box.color.g, box.color.b, box.color.a = r, g, b, a
            label = Marker()
            label.header, label.ns, label.id, label.type, label.action = arr.header, "labels", o["id"], Marker.TEXT_VIEW_FACING, Marker.ADD
            label.pose.position = Point(x=o["x"], y=o["y"], z=o["z"] + max(0.15, o["size"]) * 0.5 + 0.15)
            label.pose.orientation.w = 1.0
            label.scale.z = 0.18
            label.color.r = label.color.g = label.color.b = 1.0
            label.color.a = 1.0 if o["visible"] else 0.5
            label.text = "%s #%d" % (o["name"], o["id"])
            markers.markers += [box, label]
        for tid in (self._marker_ids - live) | set(gone):
            for ns in ("objects", "labels"):
                m = Marker()
                m.header.frame_id, m.ns, m.id, m.action = self.map_frame, ns, tid, Marker.DELETE
                markers.markers.append(m)
        self._marker_ids = live
        self.tracks_pub.publish(arr)
        self.markers_pub.publish(markers)
        doc = {"stamp": now, "frame": self.map_frame, "objects": snap}
        if self.florence:
            doc["florence"] = self.florence
        self.objects_pub.publish(String(data=json.dumps(doc)))


def main():
    rclpy.init()
    node = ObjectTracker()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
