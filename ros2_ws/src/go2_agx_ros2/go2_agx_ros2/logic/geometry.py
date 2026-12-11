"""Pure geometry of the Go2 perception nodes (no ROS import; numpy only where noted).

Every formula is copied from the ROS 1 originals so that ROS 1 and ROS 2 give the same numbers:
  scripts/yolo_cmd_bridge.py           to_map, goal_in_front, reachable_goal, objects, flo_table
  go2_agx/agx/yolo_gpu/yolo_detector_gpu.py   unproject_pinhole, get_object_depth, get_depth_m, letterbox
  go2_agx/agx/florence_cmd_relay.py    object_3d
Camera frame convention (Odin1 optical frame): x right, y down, z forward.
"""
import math
import re


# ---------------------------------------------------------------- frames
def yaw_of_quat(x, y, z, w):
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def yaw_to_quat_zw(yaw):
    """Planar yaw -> (qz, qw)."""
    return math.sin(yaw / 2), math.cos(yaw / 2)


def point_to_map_xy(t, r, x, y, z):
    """Camera point -> map x, y. t = (tx, ty, tz), r = (qx, qy, qz, qw) of the TF map <- frame.
    Manual quaternion rotation v' = q * v * q^-1, identical to yolo_cmd_bridge.to_map."""
    qx, qy, qz, qw = r
    ix = qw * x + qy * z - qz * y
    iy = qw * y + qz * x - qx * z
    iz = qw * z + qx * y - qy * x
    iw = -qx * x - qy * y - qz * z
    rx = ix * qw + iw * -qx + iy * -qz - iz * -qy
    ry = iy * qw + iw * -qy + iz * -qx - ix * -qz
    return rx + t[0], ry + t[1]


# ---------------------------------------------------------------- camera-relative bearings
def camera_dist_angle(x, z):
    """Distance on the floor plane and angle in degrees (plus = RIGHT, x is right) of a camera point."""
    return math.hypot(x, z), math.degrees(math.atan2(x, z))


def camera_side(ang_deg):
    """Text of yolo_cmd_bridge 'list': 'ahead' inside 10 deg, else 'N deg right|left'."""
    return "ahead" if abs(ang_deg) < 10 else "%d deg %s" % (abs(ang_deg), "right" if ang_deg > 0 else "left")


def map_relative_side(ox, oy, rx, ry, ryaw):
    """Distance and text direction of a map point seen from the robot (flo_table): plus angle = LEFT."""
    d = math.hypot(ox - rx, oy - ry)
    a = math.degrees(math.atan2(oy - ry, ox - rx) - ryaw)
    a = (a + 180) % 360 - 180
    side = "ahead" if abs(a) < 10 else ("behind" if abs(a) > 150 else "%d deg %s" % (abs(a), "left" if a > 0 else "right"))
    return d, side


def bearing_deg(px, py, rx, ry, ryaw):
    """Bearing of a map point from the robot, degrees, plus = left (follow loop)."""
    ang = math.atan2(py - ry, px - rx) - ryaw
    return math.degrees(math.atan2(math.sin(ang), math.cos(ang)))


# ---------------------------------------------------------------- goals
def goal_in_front(ox, oy, rx, ry, standoff):
    """Goal standoff m in front of the object on the robot's side, facing the object.
    Returns (gx, gy, yaw, L) with L = robot-object distance."""
    dx, dy = rx - ox, ry - oy
    L = math.hypot(dx, dy) or 1.0
    gx, gy = ox + dx / L * standoff, oy + dy / L * standoff
    yaw = math.atan2(oy - gy, ox - gx)
    return gx, gy, yaw, L


def goal_candidates(ox, oy, rx, ry, standoff):
    """The goals reachable_goal tries, in order: (gx, gy, yaw, d, da_deg)."""
    base = math.atan2(ry - oy, rx - ox)
    for d in (standoff, standoff + 0.3, standoff + 0.6, standoff + 1.0, standoff + 1.5):
        for da in (0, 30, -30, 60, -60):
            a = base + math.radians(da)
            cx, cy = ox + d * math.cos(a), oy + d * math.sin(a)
            gx, gy, yaw, _ = goal_in_front(ox, oy, cx, cy, d)
            yield gx, gy, yaw, d, da


def candidate_text(d, da):
    return "%.1f m from it%s" % (d, "" if da == 0 else ", %d deg to the side" % abs(da))


def ahead_of_robot(gx, gy, rx, ry, ryaw):
    return (gx - rx) * math.cos(ryaw) + (gy - ry) * math.sin(ryaw)


def motion_since(prev, rx, ry, ryaw):
    """(forward, sideways, dyaw_deg) of the robot since prev = (x, y, yaw), in prev's frame."""
    ddx, ddy = rx - prev[0], ry - prev[1]
    fwd = ddx * math.cos(prev[2]) + ddy * math.sin(prev[2])
    side = -ddx * math.sin(prev[2]) + ddy * math.cos(prev[2])
    dyaw = math.degrees(math.atan2(math.sin(ryaw - prev[2]), math.cos(ryaw - prev[2])))
    return fwd, side, dyaw


# ---------------------------------------------------------------- camera model
def parse_calib(txt):
    """Odin1 calib.yaml (A11, A12, A22, u0, v0) -> K dict used by the pinhole unprojection."""
    def g(k):
        return float(re.search(r"^\s*%s:\s*([-+0-9.eE]+)" % k, txt, re.M).group(1))
    return {"fx": g("A11"), "fy": g("A22"), "cx": g("u0"), "cy": g("v0"), "skew": g("A12")}


# Built-in intrinsics of yolo_detector_gpu.py (another Odin1, O1-N090100030): fallback only.
DEFAULT_K = {"fx": 7.3118660487066472e02, "fy": 7.3103919402862072e02, "cx": 8.1792273080715278e02,
             "cy": 6.7415986395892662e02, "skew": -3.1721597080498198e-01}


def unproject_pinhole(u, v, depth, K, depth_mode="z"):
    my = (v - K["cy"]) / K["fy"]
    mx = (u - K["cx"] - K["skew"] * my) / K["fx"]
    z = depth if depth_mode == "z" else depth / math.sqrt(1.0 + mx * mx + my * my)
    return float(mx * z), float(my * z), float(z)


def depth_center_median(depth, u, v):
    """Their 5x5 median at the box centre (fallback for tiny boxes). depth: numpy HxW float32 metres."""
    import numpy as np
    h, w = depth.shape[:2]
    u = int(np.clip(u, 0, w - 1))
    v = int(np.clip(v, 0, h - 1))
    patch = depth[max(0, v - 2):min(h, v + 3), max(0, u - 2):min(w, u + 3)]
    vals = patch[np.isfinite(patch)]
    if vals.size == 0:
        return None
    return float(np.median(vals))


def box_depth(depth, x1, y1, x2, y2, percentile=20.0, min_points=20):
    """Lidar depth of the OBJECT: percentile of valid points in the box shrunk 10 % per side.
    Returns None when fewer than min_points valid points."""
    import numpy as np
    h, w = depth.shape[:2]
    bw, bh = x2 - x1, y2 - y1
    xa, xb = int(np.clip(x1 + 0.1 * bw, 0, w - 1)), int(np.clip(x2 - 0.1 * bw, 1, w))
    ya, yb = int(np.clip(y1 + 0.1 * bh, 0, h - 1)), int(np.clip(y2 - 0.1 * bh, 1, h))
    patch = depth[ya:yb, xa:xb]
    vals = patch[np.isfinite(patch) & (patch > 0.15) & (patch < 40.0)]
    if vals.size >= min_points:
        return float(np.percentile(vals, percentile))
    return None


def object_depth(depth, x1, y1, x2, y2, u, v, percentile=20.0):
    """yolo_detector_gpu.get_object_depth: box percentile, else the centre median."""
    d = box_depth(depth, x1, y1, x2, y2, percentile, 20)
    return d if d is not None else depth_center_median(depth, u, v)


# ---------------------------------------------------------------- YOLO pre/post processing (numpy + cv2)
def letterbox(img, new_shape=640, color=(114, 114, 114), stride=32, auto=True):
    """YOLOv5 letterbox as in their detector (auto=True: minimum rectangle)."""
    import cv2
    import numpy as np
    shape = img.shape[:2]
    if isinstance(new_shape, int):
        new_shape = (new_shape, new_shape)
    r = min(new_shape[0] / shape[0], new_shape[1] / shape[1])
    new_unpad = int(round(shape[1] * r)), int(round(shape[0] * r))
    dw, dh = new_shape[1] - new_unpad[0], new_shape[0] - new_unpad[1]
    if auto:
        dw, dh = np.mod(dw, stride), np.mod(dh, stride)
    dw /= 2
    dh /= 2
    if shape[::-1] != new_unpad:
        img = cv2.resize(img, new_unpad, interpolation=cv2.INTER_LINEAR)
    top, bottom = int(round(dh - 0.1)), int(round(dh + 0.1))
    left, right = int(round(dw - 0.1)), int(round(dw + 0.1))
    img = cv2.copyMakeBorder(img, top, bottom, left, right, cv2.BORDER_CONSTANT, value=color)
    return img, (r, r), (dw, dh)


def scale_boxes(img1_shape, boxes, img0_shape):
    """YOLOv5 utils.general.scale_boxes (numpy): letterbox pixels -> original image pixels, clipped.
    boxes: list of [x1, y1, x2, y2]. Returns a new list."""
    gain = min(img1_shape[0] / img0_shape[0], img1_shape[1] / img0_shape[1])
    padx = (img1_shape[1] - img0_shape[1] * gain) / 2
    pady = (img1_shape[0] - img0_shape[0] * gain) / 2
    out = []
    for x1, y1, x2, y2 in boxes:
        b = [(x1 - padx) / gain, (y1 - pady) / gain, (x2 - padx) / gain, (y2 - pady) / gain]
        b[0] = min(max(b[0], 0), img0_shape[1])
        b[2] = min(max(b[2], 0), img0_shape[1])
        b[1] = min(max(b[1], 0), img0_shape[0])
        b[3] = min(max(b[3], 0), img0_shape[0])
        out.append([float(round(c)) for c in b])
    return out


def box_to_camera(x1, y1, x2, y2, depth_img, K, w0, h0, percentile=20.0, depth_mode="z"):
    """Box in the undistorted image + lidar depth image -> (X, Y, Z, depth_m) in the camera frame or None.
    Same steps as their detector: centre pixel clipped, object depth, pinhole unprojection."""
    import numpy as np
    u = int(np.clip((x1 + x2) / 2.0, 0, w0 - 1))
    v = int(np.clip((y1 + y2) / 2.0, 0, h0 - 1))
    d = object_depth(depth_img, x1, y1, x2, y2, u, v, percentile)
    if d is None or not np.isfinite(d) or d <= 0:
        return None
    X, Y, Z = unproject_pinhole(u, v, d, K, depth_mode)
    return X, Y, Z, d
