"""Camera geometry of the Odin1, no ROS (Python 3.8+, numpy): 2D box -> 3D point from the lidar depth image, and camera
point -> map.

Box -> 3D: the box shrunk 10 % per side, the valid lidar depths inside it, their 20th percentile = the nearest surfaces
of the object, not what is seen through it (a chair's box centre shows the wall behind). The box centre pixel is
unprojected at that depth with the pinhole model of THIS Odin1 (calib.yaml). The depth image is pcd2depth's: the lidar
projected into the undistorted camera image, same size and intrinsics.
"""
import math
import re

import numpy as np

# The Odin1 as the nodes see it: camera image, lidar depth image (pcd2depth, same pixels), frames, calibration file
RGB_TOPIC, DEPTH_TOPIC = "/odin1/image/undistorted", "/odin1/depth_img_competetion"
MAP_FRAME, CAMERA_FRAME = "map", "camera_link"   # CAMERA_FRAME: for messages without a frame (OpenCV optical frame)
CALIB_FILE = "/calib.yaml"                        # the Odin1 driver's calibration (in odin-agx)


def load_intrinsics(path=CALIB_FILE):
    """Pinhole intrinsics from the Odin1 calib.yaml written by the driver (A11 = fx, A22 = fy, u0/v0 = centre, A12 = skew)."""
    txt = open(path).read()
    g = lambda k: float(re.search(r"^\s*%s:\s*([-+0-9.eE]+)" % k, txt, re.M).group(1))
    return {"fx": g("A11"), "fy": g("A22"), "cx": g("u0"), "cy": g("v0"), "skew": g("A12")}


def units_of(encoding):
    """Metres per pixel unit of a sensor_msgs/Image depth encoding (16UC1 / mono16 are millimetres)."""
    return 0.001 if encoding in ("16UC1", "mono16") else 1.0


def nearest(items, stamp):
    """(stamp, msg) items -> the item closest in time to stamp (None if empty; stamp <= 0 = the newest)."""
    items = list(items)
    if not items:
        return None
    return max(items, key=lambda it: it[0]) if stamp <= 0 else min(items, key=lambda it: abs(it[0] - stamp))


def box_depths(depth, box, units=1.0, min_pts=20, small_min_pts=5, small_area=4000):
    """The valid lidar depths (m) in box (x1, y1, x2, y2, pixels of the depth image) shrunk 10 % per side, or None when
    there are too few (small/far boxes may pass with small_min_pts). depth: the raw image (units = metres per unit);
    only the box is converted."""
    h, w = depth.shape[:2]
    x0, y0, x1, y1 = box
    bw, bh = x1 - x0, y1 - y0
    xa, xb = int(np.clip(x0 + 0.1 * bw, 0, w - 1)), int(np.clip(x1 - 0.1 * bw, 1, w))
    ya, yb = int(np.clip(y0 + 0.1 * bh, 0, h - 1)), int(np.clip(y1 - 0.1 * bh, 1, h))
    v = depth[ya:yb, xa:xb].astype(np.float32, copy=False)   # 0.15-40 m, compared in the image's own units
    v = v[np.isfinite(v) & (v > 0.15 / units) & (v < 40.0 / units)] * units
    return v if v.size >= (min_pts if bw * bh > small_area else small_min_pts) else None


def box_depth(depth, box, percentile=20.0, units=1.0):
    """Depth (m) of the object in box: the percentile of its lidar depths (its nearest surfaces), or None."""
    v = box_depths(depth, box, units)
    return None if v is None else float(np.percentile(v, percentile))


def unproject(K, u, v, z):
    """Pixel (u, v) at depth z (along the optical axis) -> (x, y, z) in the camera frame (x right, y down, z forward)."""
    my = (v - K["cy"]) / K["fy"]
    mx = (u - K["cx"] - K["skew"] * my) / K["fx"]
    return float(mx * z), float(my * z), float(z)


def box_to_3d(K, depth, box, percentile=20.0, units=1.0):
    """Box -> (x, y, z) of its centre ray at the object's depth, or None."""
    z = box_depth(depth, box, percentile, units)
    if z is None:
        return None
    return unproject(K, (box[0] + box[2]) / 2.0, (box[1] + box[3]) / 2.0, z)


def box_size_m(K, box, z):
    """Metric (width, height) of a box at depth z."""
    return (box[2] - box[0]) * z / K["fx"], (box[3] - box[1]) * z / K["fy"]


def box_3d(K, depth, box, percentile=20.0, units=1.0):
    """Box -> ((x, y, z) of its centre ray at the object's depth, (width, height, depth) in m, number of lidar points
    used), or None.
    Width and height: the box at that depth. Depth (along the view, rough, no model): the lidar sees only the front
    of the object, so twice the spread of its points behind the nearest surface, counting only points within its
    width (farther ones are what is seen past it), and never more than its width."""
    v = box_depths(depth, box, units)
    if v is None:
        return None
    z = float(np.percentile(v, percentile))
    w, h = box_size_m(K, box, z)
    behind = v[(v >= z) & (v <= z + w)]
    d = min(w, 2.0 * (float(np.percentile(behind, 90)) - z)) if behind.size else 0.0
    return unproject(K, (box[0] + box[2]) / 2.0, (box[1] + box[3]) / 2.0, z), (w, h, d), int(v.size)


def pose_matrix(t, r):
    """t = (tx, ty, tz), r = (qx, qy, qz, qw) -> the 4 x 4 transform (e.g. map <- camera frame from TF)."""
    x, y, z, w = r
    m = np.eye(4)
    m[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    m[:3, 3] = t
    return m


def scale_intrinsics(K, sx, sy):
    """Intrinsics (load_intrinsics) of the image scaled by (sx, sy), pixel centres kept."""
    return {"fx": K["fx"] * sx, "fy": K["fy"] * sy, "skew": K["skew"] * sx,
            "cx": (K["cx"] + 0.5) * sx - 0.5, "cy": (K["cy"] + 0.5) * sy - 0.5}


def reduce_depth(depth, stride, max_depth):
    """H x W depth (m; 0, NaN, inf = none) -> (H / stride) x (W / stride): the nearest valid depth of each block (the
    lidar is sparse: a block keeps its nearest return), NaN = none; depths past max_depth dropped."""
    h, w = (depth.shape[0] // stride) * stride, (depth.shape[1] // stride) * stride
    d = np.where(np.isfinite(depth) & (depth > 0) & (depth <= max_depth), depth, np.inf)[:h, :w]
    d = d.reshape(h // stride, stride, w // stride, stride).min(axis=(1, 3))
    return np.where(np.isfinite(d), d, np.nan).astype(np.float32)


def point_to_map(t, r, x, y, z):
    """Camera point -> map (x, y, z). t = (tx, ty, tz), r = (qx, qy, qz, qw): the TF map <- camera frame.
    The quaternion rotation v' = q v q^-1 of scripts/yolo_cmd_bridge.py to_map, with the height."""
    qx, qy, qz, qw = r
    ix = qw * x + qy * z - qz * y
    iy = qw * y + qz * x - qx * z
    iz = qw * z + qx * y - qy * x
    iw = -qx * x - qy * y - qz * z
    rx = ix * qw + iw * -qx + iy * -qz - iz * -qy
    ry = iy * qw + iw * -qy + iz * -qx - ix * -qz
    rz = iz * qw + iw * -qz + ix * -qy - iy * -qx
    return rx + t[0], ry + t[1], rz + t[2]


def yaw_of_quat(x, y, z, w):
    """Planar yaw (rad) of a quaternion."""
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
