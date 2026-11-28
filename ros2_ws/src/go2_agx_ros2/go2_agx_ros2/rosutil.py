"""Small rclpy helpers shared by the nodes. Works on Humble (Python 3.10) and Jazzy (Python 3.12):
only APIs present in both are used (no AsyncParameterClient, no MessageInfo callbacks)."""
import os
import threading

import numpy as np
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)

from .logic.geometry import DEFAULT_K, parse_calib

# ROS 1 "latch=True" == ROS 2 transient_local. Subscribers that must get the latched value use the same.
LATCHED = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
RELIABLE_1 = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.VOLATILE)
RELIABLE_10 = QoSProfile(depth=10, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
# Best effort subscribers receive from best-effort AND reliable publishers (camera drivers, the sim bridge).
SENSOR = qos_profile_sensor_data


def stamp_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def call_service(client, request, timeout=2.0):
    """Blocking service call from a thread that is NOT the executor thread (the executor spins elsewhere).
    Raises RuntimeError when the service is missing or does not answer in time."""
    if not client.wait_for_service(timeout_sec=timeout):
        raise RuntimeError("service %s not available" % client.srv_name)
    done = threading.Event()
    fut = client.call_async(request)
    fut.add_done_callback(lambda _f: done.set())
    if not done.wait(timeout + 5.0):
        try:
            client.remove_pending_request(fut)
        except Exception:  # noqa: BLE001
            pass
        raise RuntimeError("service %s did not answer" % client.srv_name)
    if fut.exception() is not None:
        raise RuntimeError(str(fut.exception()))
    return fut.result()


def image_to_bgr(msg):
    """sensor_msgs/Image or CompressedImage -> numpy HxWx3 uint8 BGR (no cv_bridge needed)."""
    import cv2
    if hasattr(msg, "format"):  # CompressedImage
        img = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            raise ValueError("cannot decode compressed image (%s)" % msg.format)
        return img
    enc = msg.encoding.lower()
    ch = {"bgr8": 3, "rgb8": 3, "bgra8": 4, "rgba8": 4, "mono8": 1, "8uc1": 1, "8uc3": 3}.get(enc)
    if ch is None:
        raise ValueError("unsupported image encoding %s" % msg.encoding)
    buf = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step)
    img = buf[:, :msg.width * ch].reshape(msg.height, msg.width, ch) if ch > 1 else buf[:, :msg.width]
    if enc == "rgb8":
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    if enc == "rgba8":
        return cv2.cvtColor(img, cv2.COLOR_RGBA2BGR)
    if enc == "bgra8":
        return cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)
    if ch == 1:
        return cv2.cvtColor(np.ascontiguousarray(img), cv2.COLOR_GRAY2BGR)
    return np.ascontiguousarray(img)


def depth_to_m(msg):
    """sensor_msgs/Image depth -> numpy HxW float32 metres (32FC1 metres, 16UC1/mono16 millimetres)."""
    enc = msg.encoding.lower()
    if enc == "32fc1":
        dt, scale = np.dtype("<f4") if not msg.is_bigendian else np.dtype(">f4"), 1.0
    elif enc in ("16uc1", "mono16"):
        dt, scale = np.dtype("<u2") if not msg.is_bigendian else np.dtype(">u2"), 0.001
    else:
        raise ValueError("unsupported depth encoding %s" % msg.encoding)
    row = msg.step // dt.itemsize
    d = np.frombuffer(bytes(msg.data), dt).reshape(msg.height, row)[:, :msg.width].astype(np.float32)
    return d * scale if scale != 1.0 else d


def load_intrinsics(node, logger, fallback_default=True):
    """Camera intrinsics, first match wins: params fx/fy/cx/cy(/skew) > calib_file (Odin1 calib.yaml) >
    built-in (other Odin1; only with fallback_default). calib_file "" or "none" = skip. Returns (K or None, text of the source).
    A CameraInfo topic (param camera_info_topic) can replace K later, see CameraInfoK."""
    fx = float(node.get_parameter("fx").value)
    if fx > 0:
        K = {"fx": fx, "fy": float(node.get_parameter("fy").value), "cx": float(node.get_parameter("cx").value),
             "cy": float(node.get_parameter("cy").value), "skew": float(node.get_parameter("skew").value)}
        return K, "parameters"
    path = str(node.get_parameter("calib_file").value)
    if path and path.lower() != "none":
        try:
            with open(os.path.expanduser(path)) as f:
                return parse_calib(f.read()), path
        except Exception as e:  # noqa: BLE001
            logger.warn("calib file %s not read (%s)" % (path, e))
    if fallback_default:
        return dict(DEFAULT_K), "built-in (other Odin1)"
    return None, "none"


def declare_intrinsics(node, calib_default="/calib.yaml"):
    for name, val in (("fx", 0.0), ("fy", 0.0), ("cx", 0.0), ("cy", 0.0), ("skew", 0.0)):
        node.declare_parameter(name, val)
    node.declare_parameter("calib_file", calib_default)
    node.declare_parameter("camera_info_topic", "")


def k_from_camera_info(msg):
    k = list(msg.k)
    return {"fx": k[0], "fy": k[4], "cx": k[2], "cy": k[5], "skew": k[1]}
