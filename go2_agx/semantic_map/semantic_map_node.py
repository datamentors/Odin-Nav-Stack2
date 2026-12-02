#!/usr/bin/env python3
"""Semantic map MVP (ROS 1 Noetic, Python 3.8; runs in the ons2-go2 container): keeps every object the detectors saw,
in the map frame, with its metadata, and publishes it. See README.md next to this file. The store and the geometry
have no ROS inside: go2_agx/agx/perception_core (on PYTHONPATH, see scripts/ons2_go2_agx.sh).

In:   /perception/objects      std_msgs/String JSON per frame (GPU detector, go2_agx/agx/detector): name, score, box,
                               track_id, xyz (camera frame, m), size (m), OpenCLIP embedding (some frames)
      /florence/objects_3d     std_msgs/String JSON (Florence-2 relay): its objects with a 3D point
      TF map <- camera frame at the photo's time stamp
      /semantic_map/command    std_msgs/String: "clear" | "save"
      /perception/caption      std_msgs/String JSON {"id", "caption"}: the GPU detector's captioner on an object's image,
                               asked on /perception/caption_request (one published object at a time)
      /map                     nav_msgs/OccupancyGrid (map_server): the background of the saved top view
      /semantic_map/query      std_msgs/String: a text ("chair", "the red suitcase"): the objects matching it, by class
                               and by OpenCLIP similarity (the text's embedding comes from the GPU detector:
                               /perception/embed_text -> /perception/text_embedding)
Out:  /semantic_map/objects    std_msgs/String JSON (latched), 1 Hz: the stored objects (see README)
      /semantic_map/markers    visualization_msgs/MarkerArray: a box (its size) + label per object, in the map frame
                               (RViz / Foxglove, on top of /map)
      /semantic_map/query/result  std_msgs/String JSON {"text", "by": "class + appearance" | "class", "matches":
                               [{"id", "label", "score", "position", "size", "observations", "map"}]} (best first)
Params: ~classes   comma-separated labels to keep (empty = all), e.g. "suitcase" to map only what is being looked for
        ~save_dir  folder for the saved map (SEMANTIC_MAP_DIR in ~/.config/go2_agx/network.env; empty = not saved):
                   each run writes <save_dir>/<YYYYmmdd_HHMMSS>/semantic_map.json (the objects, each with "crop" and
                   "mask": its first image and instance mask under crops/), crops/<id>.jpg, crops/<id>_mask.png and
                   bev.png (top view on /map), every SAVE_EVERY_S s,
                   on "save" and at shutdown
"""
import base64
import json
import math
import os
import queue
import threading
import time

import cv2
import numpy as np
import rospy
import tf2_ros
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from perception_core import debug_bev_image as bev_image
from perception_core.geometry import point_to_map, yaw_of_quat
from perception_core.object_store import ObjectStore, Params
from perception_core.perception import unpack

MAP_FRAME, CAMERA_FRAME = "map", "camera_link"   # CAMERA_FRAME: for messages without a frame
MIN_SCORE = 0.4        # weaker detections are not mapped
MAX_RANGE_M = 8.0      # far lidar points on small boxes are unreliable
FLORENCE_SCORE = 0.9   # Florence-2 gives no score; its objects count as confident sightings
SAVE_EVERY_S = 30.0
TEXT_EMBEDDING_WAIT_S = 3.0
CAPTION_WAIT_S = 30.0   # a caption request without an answer by then is given up (asked again later)   # the GPU detector answers in ~0.1 s; without it, queries match by class only


class SemanticMapNode:
    def __init__(self):
        self.classes = {c.strip().lower() for c in str(rospy.get_param("~classes", "")).split(",") if c.strip()}
        self.store = ObjectStore(Params())
        self.store.map_name = rospy.get_param("/map_planner/map_file_name", None)   # objects record it: "map"
        self.lock = threading.Lock()
        self.stats = {"frames": 0, "placed": 0, "no_tf": 0, "skipped": 0}
        self.latest_stamp = 0.0
        self.grid = None
        save_dir = str(rospy.get_param("~save_dir", "")).strip()
        self.run_dir = os.path.join(os.path.expanduser(save_dir), time.strftime("%Y%m%d_%H%M%S")) if save_dir else None
        self.tfb = tf2_ros.Buffer(rospy.Duration(30.0))   # photos can be a few s old (Florence): keep 30 s of TF
        tf2_ros.TransformListener(self.tfb)
        self.pub_objects = rospy.Publisher("/semantic_map/objects", String, queue_size=1, latch=True)
        self.pub_markers = rospy.Publisher("/semantic_map/markers", MarkerArray, queue_size=1)
        self.pub_result = rospy.Publisher("/semantic_map/query/result", String, queue_size=5)
        self.pub_embed = rospy.Publisher("/perception/embed_text", String, queue_size=5)
        self.pub_caption_req = rospy.Publisher("/perception/caption_request", String, queue_size=1)
        self.caption_wait = None   # (object id, wall time asked): one caption request at a time
        rospy.Subscriber("/perception/caption", String, self._on_caption, queue_size=5)
        self.text_vecs = queue.Queue()
        rospy.Subscriber("/perception/text_embedding", String, lambda m: self.text_vecs.put(json.loads(m.data)), queue_size=5)
        rospy.Subscriber("/semantic_map/query", String, self._on_query, queue_size=5)
        rospy.Subscriber("/perception/objects", String, self._on_perception, queue_size=5)
        rospy.Subscriber("/florence/objects_3d", String, self._on_florence, queue_size=2)
        rospy.Subscriber("/semantic_map/command", String, self._on_command, queue_size=5)
        rospy.Subscriber("/map", OccupancyGrid, self._on_map, queue_size=1)
        rospy.Timer(rospy.Duration(1.0), self._publish)
        if self.run_dir:
            threading.Thread(target=self._autosave, daemon=True).start()
            rospy.on_shutdown(self.save)
        rospy.loginfo("[semantic_map] ready: classes %s, min score %.2f, merge within %.2f m, publish after %d sightings"
                      % (",".join(sorted(self.classes)) or "all", MIN_SCORE, self.store.p.assoc_dist_m,
                         self.store.p.min_observations))

    # ------------------------------------------------------------------ inputs
    def _ingest(self, frame, stamp, items, source):
        """items: [{"label", "score", "xyz", optional "size", "track_id", "box"}] in the camera frame. The camera ->
        map transform at the photo's time is looked up once per message, outside the lock."""
        keep = []
        for it in items:
            xyz = it.get("xyz")
            dist = math.hypot(xyz[0], xyz[2]) if xyz is not None else None
            if (dist is not None and it["score"] >= MIN_SCORE and dist <= MAX_RANGE_M
                    and (not self.classes or it["label"].lower() in self.classes)):
                keep.append((it, dist))
        tf = None
        if keep:
            try:
                t = self.tfb.lookup_transform(MAP_FRAME, frame, rospy.Time.from_sec(stamp), rospy.Duration(0.2)).transform
                tf = ((t.translation.x, t.translation.y, t.translation.z),
                      (t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w))
            except Exception:
                pass
        with self.lock:
            self.stats["frames"] += 1
            self.stats["skipped"] += len(items) - len(keep)
            self.latest_stamp = max(self.latest_stamp, stamp)
            if keep and tf is None:
                self.stats["no_tf"] += len(keep)
                return
            if not keep:
                return
            camera = point_to_map(tf[0], tf[1], 0.0, 0.0, 0.0)[:2]   # where the camera was (observation directions)
            for it, dist in keep:
                self.store.ingest({"label": it["label"], "score": it["score"], "source": source,
                                   "position": point_to_map(tf[0], tf[1], *it["xyz"]), "size": it.get("size"),
                                   "track_id": it.get("track_id"), "box": it.get("box"), "distance": round(dist, 2),
                                   "camera": camera, "depth_points": it.get("depth_points"),
                                   "embedding": it.get("embedding"), "crop": it.get("crop"), "mask": it.get("mask"),
                                   "sharpness": it.get("sharpness")}, stamp)
            self.stats["placed"] += len(keep)

    def _on_perception(self, m):
        d = json.loads(m.data)
        items = [{"label": o["name"], "score": float(o["score"]), "xyz": o.get("xyz"), "size": o.get("size"),
                  "track_id": o.get("track_id"), "box": o.get("box"), "embedding": unpack(o.get("embedding")),
                  "crop": o.get("crop"), "mask": o.get("mask"), "sharpness": o.get("sharpness"),
                  "depth_points": o.get("depth_points")}
                 for o in d.get("objects", [])]
        self._ingest(d.get("frame_id") or CAMERA_FRAME, float(d["stamp"]), items, d.get("detector", "detector"))

    def _on_florence(self, m):
        d = json.loads(m.data)
        if d.get("cleared") or not d.get("objects"):
            return   # Florence "clean" only removes its F objects from the YOLO bridge, not from the map
        items = [{"label": o.get("label") or d.get("phrase") or o.get("name", "object"), "score": FLORENCE_SCORE,
                  "xyz": [o["x"], o["y"], o["z"]], "box": o.get("box")} for o in d["objects"]]
        self._ingest(d.get("frame") or CAMERA_FRAME, float(d.get("stamp") or 0.0), items, "florence")

    def _on_map(self, m):
        i = m.info
        self.grid = {"data": np.asarray(m.data, np.int8).reshape(i.height, i.width), "resolution": i.resolution,
                     "origin": (i.origin.position.x, i.origin.position.y)}

    def _ask_caption(self):
        """The next object without a description goes to the captioner (one at a time; a lost answer after 30 s)."""
        now = time.time()
        if self.caption_wait is not None and now - self.caption_wait[1] < CAPTION_WAIT_S:
            return
        with self.lock:
            o = self.store.next_to_caption(now)
            req = {"id": o.id, "crop": o.crop} if o is not None else None
        self.caption_wait = (req["id"], now) if req else None
        if req:
            self.pub_caption_req.publish(String(data=json.dumps(req)))

    def _on_caption(self, m):
        d = json.loads(m.data)
        with self.lock:
            self.store.set_caption(d["id"], d.get("caption"))
        if self.caption_wait is not None and self.caption_wait[0] == d["id"]:
            self.caption_wait = None
        self._ask_caption()

    def _on_command(self, m):
        if m.data.strip().lower() == "save":
            self.save()
            return
        if m.data.strip().lower() == "clear":
            with self.lock:
                self.store.clear()
            rospy.loginfo("[semantic_map] cleared")
            self._publish(None)

    def _text_vec(self, text):
        """The text's OpenCLIP embedding from the GPU detector, or None (no answer in TEXT_EMBEDDING_WAIT_S)."""
        while not self.text_vecs.empty():
            self.text_vecs.get_nowait()
        self.pub_embed.publish(String(data=text))
        t0 = time.time()
        while time.time() - t0 < TEXT_EMBEDDING_WAIT_S:
            try:
                r = self.text_vecs.get(timeout=0.1)
            except queue.Empty:
                continue
            if r["text"] == text:
                return unpack(r["embedding"])
        return None

    def _on_query(self, m):
        text = m.data.strip()
        vec = self._text_vec(text)
        with self.lock:
            found = self.store.query(text, vec)
            matches = [dict({k: o.to_dict()[k] for k in ("id", "label", "position", "size", "observations", "map")},
                            score=round(sc, 3)) for sc, o in found]
        self.pub_result.publish(String(data=json.dumps({"text": text, "by": "class + appearance" if vec is not None
                                                        else "class", "matches": matches})))

    # ------------------------------------------------------------------ saving
    def _autosave(self):   # wall clock: also while a replayed bag pauses
        while not rospy.is_shutdown():
            time.sleep(SAVE_EVERY_S)
            self.save()

    def _robot(self):
        try:
            t = self.tfb.lookup_transform(MAP_FRAME, "base_link", rospy.Time(0), rospy.Duration(0.1)).transform
        except Exception:
            return None
        q = t.rotation
        return t.translation.x, t.translation.y, yaw_of_quat(q.x, q.y, q.z, q.w)

    def save(self):
        """The map to self.run_dir: semantic_map.json, crops/<id>.jpg and crops/<id>_mask.png (the object's image and
        mask; removed when the object is forgotten), bev.png."""
        if not self.run_dir:
            rospy.logwarn("[semantic_map] save: no ~save_dir (SEMANTIC_MAP_DIR)")
            return
        with self.lock:
            doc = self.store.to_dict(self.latest_stamp, MAP_FRAME)
            images = {o.id: {"crop": o.crop, "mask": o.mask} for o in self.store.published()}
        os.makedirs(os.path.join(self.run_dir, "crops"), exist_ok=True)
        keep = set()
        for o in doc["objects"]:
            for key, name in (("crop", "%d.jpg"), ("mask", "%d_mask.png")):
                data, o[key] = images[o["id"]][key], None
                if data:
                    o[key] = "crops/" + name % o["id"]
                    keep.add(os.path.basename(o[key]))
                    with open(os.path.join(self.run_dir, o[key]), "wb") as f:   # rewritten: a blurry one may be replaced
                        f.write(base64.b64decode(data))
        for f in os.listdir(os.path.join(self.run_dir, "crops")):   # objects forgotten since the last save
            if f not in keep:
                os.remove(os.path.join(self.run_dir, "crops", f))
        doc["bev"] = "bev.png"
        cv2.imwrite(os.path.join(self.run_dir, "bev.png"), bev_image.render(doc["objects"], self.grid, self._robot()))
        tmp = os.path.join(self.run_dir, "semantic_map.json.tmp")
        with open(tmp, "w") as f:
            json.dump(doc, f, indent=1)
        os.replace(tmp, os.path.join(self.run_dir, "semantic_map.json"))   # never a half-written file
        rospy.loginfo("[semantic_map] saved %d objects to %s" % (doc["count"], self.run_dir))

    # ------------------------------------------------------------------ outputs
    def _publish(self, _event):
        if self.store.map_name is None:   # ONS2 sets it when map_planner starts: read it until it is there
            self.store.map_name = rospy.get_param("/map_planner/map_file_name", None)
        with self.lock:
            self.store.prune(self.latest_stamp)
            doc = self.store.to_dict(self.latest_stamp, MAP_FRAME)
            doc["stats"] = dict(self.stats)
        self.pub_objects.publish(String(data=json.dumps(doc)))
        self._ask_caption()
        if self.pub_markers.get_num_connections():
            self.pub_markers.publish(self._markers(doc["objects"]))

    @staticmethod
    def _markers(objects):
        arr = MarkerArray(markers=[Marker(action=Marker.DELETEALL)])
        for o in objects:
            b, g, r = (c / 255.0 for c in bev_image.label_color(o["label"]))
            for kind in (Marker.CUBE, Marker.TEXT_VIEW_FACING):
                mk = Marker(type=kind, action=Marker.ADD, id=o["id"] * 2 + (kind == Marker.TEXT_VIEW_FACING))
                mk.header.frame_id, mk.ns = MAP_FRAME, "semantic_map"
                mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = o["position"]
                mk.pose.orientation.w = 1.0
                mk.color.r, mk.color.g, mk.color.b, mk.color.a = r, g, b, 0.85
                if kind == Marker.CUBE:   # width x depth x height; the object's heading is unknown (axis-aligned)
                    w, h, d = o["size"] if o["size"] else (0.3, 0.3, 0.3)
                    mk.scale.x, mk.scale.y, mk.scale.z = max(w, 0.1), max(d, 0.1), max(h, 0.1)
                else:
                    mk.pose.position.z += 0.4
                    mk.scale.z = 0.2
                    mk.text = "#%d %s (%d)" % (o["id"], o["label"], o["observations"])
                arr.markers.append(mk)
        return arr


if __name__ == "__main__":
    rospy.init_node("semantic_map")
    SemanticMapNode()
    rospy.spin()
