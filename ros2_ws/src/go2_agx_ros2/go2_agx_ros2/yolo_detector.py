#!/usr/bin/env python3
"""yolo_detector (ROS 2 port of go2_agx/agx/yolo_gpu/yolo_detector_gpu.py).

The model runs in the HTTP service yolo_gpu_service.py (:8750, unchanged, ROS-free). This node:
  subscribes  rgb_topic (default /odin1/image/undistorted; Image or .../compressed), depth_topic
              (/odin1/depth_img_competetion, 32FC1 m or 16UC1 mm), /yolo/set_conf (Float32)
  publishes   /yolo_detections (vision_msgs/Detection2DArray, every frame, also empty)
              /yolo_detections_3d (vision_msgs/Detection3DArray, only when not empty; camera frame)
              /yolo_class_names (String JSON {"0": "person", ...}, latched = transient_local)
              /yolo_debug_image/compressed (800 px JPEG, only while subscribed), /yolo_debug_image (raw, idem)
              /yolo/console (confidence threshold echo, latched)
Same letterbox, request, depth (20th percentile in the box) and pinhole unprojection as ROS 1.
No torch: the YOLOv5 scale_boxes and the box drawing are re-implemented with numpy/cv2.
Not ported: auto_nav_mode (a demo that published /cmd_vel from detections; motion does not belong here).
"""
import json
import sys
import threading
import time
import urllib.request

import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import Float32, String
from vision_msgs.msg import (Detection2D, Detection2DArray, Detection3D, Detection3DArray,
                             ObjectHypothesisWithPose)

from .logic.geometry import box_to_camera, letterbox, scale_boxes
from .logic.reid import ReidWorker, parse_target
from .rosutil import (LATCHED, RELIABLE_1, SENSOR, declare_intrinsics, depth_to_m, image_to_bgr,
                      k_from_camera_info, load_intrinsics)

DEFAULT_IGNORE = ("airplane,bus,train,truck,boat,car,motorcycle,traffic light,fire hydrant,stop sign,"
                  "parking meter,bird,horse,sheep,cow,elephant,bear,zebra,giraffe,surfboard,skis,snowboard,"
                  "kite,skateboard")


def make_hypothesis(cls_id, score):
    h = ObjectHypothesisWithPose()
    h.hypothesis.class_id = str(int(cls_id))   # ROS 2 vision_msgs: string class_id (ROS 1: int64 id)
    h.hypothesis.score = float(score)
    return h


class YoloDetector(Node):
    def __init__(self):
        super().__init__("yolo_detector")
        p = self.declare_parameter
        self.url = p("yolo_url", "http://127.0.0.1:8750").value.rstrip("/")
        self.rgb_topic = p("rgb_topic", "/odin1/image/undistorted").value
        self.depth_topic = p("depth_topic", "/odin1/depth_img_competetion").value
        self.camera_frame = p("camera_frame", "camera_link").value
        self.depth_mode = p("depth_mode", "z").value
        self.conf_thres = float(p("conf_thres", 0.25).value)
        self.depth_percentile = float(p("depth_percentile", 20.0).value)
        self.ignore = {c.strip().lower() for c in str(p("ignore_classes", DEFAULT_IGNORE).value).split(",")
                       if c.strip()}
        self.reid_dir = p("reid_package_dir", "/opt/person_reid_pkg").value   # holds the person_reid package
        self.reid = None
        declare_intrinsics(self)
        self.K, src = load_intrinsics(self, self.get_logger(), fallback_default=True)
        self.get_logger().info("[YOLO] intrinsics from %s: fx %.1f fy %.1f cx %.1f cy %.1f"
                               % (src, self.K["fx"], self.K["fy"], self.K["cx"], self.K["cy"]))
        cinfo = self.get_parameter("camera_info_topic").value
        if cinfo:
            self.create_subscription(CameraInfo, cinfo, self._on_info, SENSOR)

        self.names = {}
        self.depth_image = None
        self._gpu_ms = 0.0
        self._img_lock = threading.Lock()
        self._img_event = threading.Event()
        self._img_latest = None

        rgb_type = CompressedImage if self.rgb_topic.endswith("/compressed") else Image
        self.create_subscription(rgb_type, self.rgb_topic, self._on_image, SENSOR)
        self.create_subscription(Image, self.depth_topic, self._on_depth, SENSOR)
        self.create_subscription(Float32, "/yolo/set_conf", self._set_conf, RELIABLE_1)
        # person Re-ID is off until a target arrives: {"name", "model_id", "gallery": [base64 float32 x 512]} (or {} to stop)
        self.create_subscription(String, "/person_reid/target", self._on_reid_target, RELIABLE_1)
        self.reid_status_pub = self.create_publisher(String, "/person_reid/status", LATCHED)
        self.det_pub = self.create_publisher(Detection2DArray, "/yolo_detections", 1)
        self.det3d_pub = self.create_publisher(Detection3DArray, "/yolo_detections_3d", 1)
        self.debug_pub = self.create_publisher(Image, "/yolo_debug_image", 1)
        self.debug_c_pub = self.create_publisher(CompressedImage, "/yolo_debug_image/compressed", 1)
        self.names_pub = self.create_publisher(String, "/yolo_class_names", LATCHED)
        self.console_pub = self.create_publisher(String, "/yolo/console", LATCHED)
        self.get_logger().info("[YOLO] RGB %s, depth %s, frame %s, service %s"
                               % (self.rgb_topic, self.depth_topic, self.camera_frame, self.url))
        threading.Thread(target=self._worker, name="yolo_worker", daemon=True).start()

    # ---- inputs
    def _on_info(self, msg):
        K = k_from_camera_info(msg)
        if K["fx"] > 0 and K != self.K:
            self.K = K
            self.get_logger().info("[YOLO] intrinsics from CameraInfo: fx %.1f fy %.1f cx %.1f cy %.1f"
                                   % (K["fx"], K["fy"], K["cx"], K["cy"]))

    def _set_conf(self, m):
        v = min(max(float(m.data), 0.01), 0.99)
        self.conf_thres = v
        self.get_logger().info("[YOLO] confidence threshold -> %.2f" % v)
        self.console_pub.publish(String(data="YOLO confidence threshold set to %.2f (%d %%)" % (v, round(v * 100))))

    def _on_image(self, msg):
        # newest-frame-only hand-off (the ROS 1 lag fix): the worker drops older frames
        with self._img_lock:
            self._img_latest = msg
        self._img_event.set()

    def _on_depth(self, msg):
        try:
            self.depth_image = depth_to_m(msg)
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn("depth image: %s" % e, throttle_duration_sec=10.0)

    # ---- model service
    def _fetch_names(self):
        while rclpy.ok():
            try:
                names = json.loads(urllib.request.urlopen(self.url + "/names", timeout=3).read())
                self.names = {int(k): str(v) for k, v in names.items()}
                break
            except Exception as e:  # noqa: BLE001
                self.get_logger().warn("[YOLO-GPU] waiting for the model service %s (%s)" % (self.url, e),
                                       throttle_duration_sec=10.0)
                time.sleep(2)
        unknown = self.ignore - {v.lower() for v in self.names.values()}
        if unknown:
            self.get_logger().warn("[YOLO] ignore_classes not in the model: %s" % ", ".join(sorted(unknown)))
        self.names_pub.publish(String(data=json.dumps({str(k): str(v) for k, v in self.names.items()})))
        self.get_logger().info("YOLO detector (service %s) ready with %d classes" % (self.url, len(self.names)))

    def _reid_status(self, error=""):
        r = self.reid
        self.reid_status_pub.publish(String(data=json.dumps(
            {"target": r.name if r else "", "ready": bool(r and r.active and not error), "error": error,
             "ms_per_crop": round(r.last_ms) if r else 0})))

    def _on_reid_target(self, msg):
        """Start looking for a person by appearance (the node does nothing for it until now), or stop."""
        try:
            doc = json.loads(msg.data or "{}")
            if not doc:
                if self.reid:
                    self.reid.clear()
                self._reid_status()
                return
            if self.reid_dir and self.reid_dir not in sys.path:
                sys.path.insert(0, self.reid_dir)
            import person_reid   # the package of dm-voice_robot_demo (mounted into the container); OpenCV runs it
            name, gallery = parse_target(doc, person_reid.MODEL_ID)
            if self.reid is None:
                self.reid = ReidWorker(person_reid.embed)
            self.reid.set_target(name, gallery)
            self.get_logger().info("[ReID] looking for %s (%d vectors)" % (name, len(gallery)))
            self._reid_status()
        except Exception as e:  # noqa: BLE001  (no package, no weights, a gallery of another model...: say why, stay off)
            self.get_logger().warn("[ReID] cannot look for the person: %s" % e)
            if self.reid:
                self.reid.clear()
            self._reid_status(str(e)[:160])

    def _infer(self, lb):
        t = time.time()
        req = urllib.request.Request(
            "%s/infer?conf=%.3f&iou=0.45" % (self.url, self.conf_thres),
            data=np.ascontiguousarray(lb).tobytes(),
            headers={"X-Shape": "%d,%d" % lb.shape[:2], "Content-Type": "application/octet-stream"}, method="POST")
        rows = json.loads(urllib.request.urlopen(req, timeout=5).read())
        self._gpu_ms = 0.9 * self._gpu_ms + 0.1 * (time.time() - t) * 1000
        return rows

    def _worker(self):
        self._fetch_names()
        while rclpy.ok():
            if not self._img_event.wait(0.5):
                continue
            with self._img_lock:
                msg, self._img_latest = self._img_latest, None
                self._img_event.clear()
            if msg is None:
                continue
            try:
                self._process(msg)
            except Exception as e:  # noqa: BLE001
                self.get_logger().error("[YOLO] processing error: %s" % e, throttle_duration_sec=5.0)

    def _process(self, msg):
        import cv2
        img = image_to_bgr(msg)
        h0, w0 = img.shape[:2]
        lb, _, _ = letterbox(img, 640, stride=32, auto=True)
        try:
            rows = self._infer(lb)
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn("[YOLO-GPU] inference request failed: %s" % e, throttle_duration_sec=5.0)
            return
        det_msg = Detection2DArray()
        det_msg.header = msg.header
        det3d_msg = Detection3DArray()
        # same stamp as the image and the 2D message (frame sync with :8730 X-Frame-Stamp-Ns); the frame is
        # named explicitly (ROS 1 left it empty = camera_link by convention)
        det3d_msg.header.stamp = msg.header.stamp
        det3d_msg.header.frame_id = self.camera_frame
        depth = self.depth_image
        draw = img.copy()
        boxes = scale_boxes(lb.shape[:2], [r[:4] for r in rows], img.shape) if rows else []
        reid = self.reid if self.reid is not None and self.reid.active else None
        people = []
        for (x1, y1, x2, y2), r in reversed(list(zip(boxes, rows))):   # same order as their reversed(det)
            conf, cls = float(r[4]), int(r[5])
            label = self.names.get(cls, str(cls))
            if label.lower() in self.ignore:
                continue
            x1, y1, x2, y2 = int(x1), int(y1), int(x2), int(y2)
            d2 = Detection2D()
            d2.bbox.center.position.x = (x1 + x2) / 2.0   # ROS 2: BoundingBox2D.center is Pose2D{position, theta}
            d2.bbox.center.position.y = (y1 + y2) / 2.0
            d2.bbox.size_x = float(x2 - x1)
            d2.bbox.size_y = float(y2 - y1)
            d2.results.append(make_hypothesis(cls, conf))
            det_msg.detections.append(d2)
            cv2.rectangle(draw, (x1, y1), (x2, y2), (56, 56, 255), 2)
            cv2.putText(draw, "%s %.2f" % (label, conf), (x1, max(12, y1 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                        (56, 56, 255), 2)
            if reid is not None and label.lower() == "person":
                people.append((x1, y1, x2, y2))
            if depth is None:
                continue
            if depth.shape[:2] != (h0, w0):
                self.get_logger().warn("depth %dx%d does not match the image %dx%d: no 3D"
                                       % (depth.shape[1], depth.shape[0], w0, h0), throttle_duration_sec=10.0)
                continue
            p = box_to_camera(x1, y1, x2, y2, depth, self.K, w0, h0, self.depth_percentile, self.depth_mode)
            if p is None:
                continue
            X, Y, Z, dm = p
            d3 = Detection3D()
            d3.results.append(make_hypothesis(cls, conf))
            if reid is not None and label.lower() == "person":
                tag = reid.tag((x1, y1, x2, y2))
                if tag:
                    d3.id = "%s|%.3f" % tag   # the Re-ID judgement of this person: the tracker puts it on the track
            d3.bbox.center.position.x = X
            d3.bbox.center.position.y = Y
            d3.bbox.center.position.z = Z
            d3.bbox.size.x = max(0.01, (x2 - x1) * dm / 800.0)
            d3.bbox.size.y = max(0.01, (y2 - y1) * dm / 800.0)
            d3.bbox.size.z = 0.01
            det3d_msg.detections.append(d3)
        if reid is not None and people:
            reid.submit(img, people)
        self.det_pub.publish(det_msg)
        if det3d_msg.detections:
            self.det3d_pub.publish(det3d_msg)
        if self.debug_pub.get_subscription_count() > 0:
            out = Image(header=msg.header, height=h0, width=w0, encoding="bgr8", is_bigendian=0, step=w0 * 3)
            out.data = draw.tobytes()
            self.debug_pub.publish(out)
        if self.debug_c_pub.get_subscription_count() > 0:
            small = cv2.resize(draw, (800, int(h0 * 800 / w0)))
            cm = CompressedImage(header=msg.header, format="jpeg")
            cm.data = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 70])[1].tobytes()
            self.debug_c_pub.publish(cm)


def main(args=None):
    rclpy.init(args=args)
    node = YoloDetector()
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
