"""Per-frame work of the GPU detector's ROS node, no ROS (Python 3.8+, numpy, OpenCV): the detector service's answer
(go2_agx/agx/services/detector_service.py, POST /detect) -> objects at full resolution with a 3D point, the mask label
image and the debug overlay; and, for 'follow N' / 'track N' in scripts/yolo_cmd_bridge.py, which object to hand to
the tracker and where its target is.

An object is the service's dict ({"name", "cls", "score", "box", "track_id", "target", "source", "mask_index", and on
the first frame of a track "embedding", plus the node's "crop" and "mask"}) plus "xyz" ([x, y, z] m, camera optical
frame: x right, y down, z forward) and "size" ([width, height, depth] m, geometry.box_3d), None without depth.
"""
import base64

import numpy as np

from . import geometry as G

TARGET_COLOR, UNTRACKED_COLOR = (0, 0, 255), (0, 200, 0)
# Classes never seen indoors: only false positives here (a chair from below -> "airplane", ceiling lights -> "car"...)
IGNORE = frozenset(("airplane,bus,train,truck,boat,car,motorcycle,traffic light,fire hydrant,stop sign,parking meter,"
                    "bird,horse,sheep,cow,elephant,bear,zebra,giraffe,surfboard,skis,snowboard,kite,skateboard").split(","))


def model_scale(w, h, input_size, scale_percent=0.0):
    """Factor to shrink the camera image by before sending it to the service (<= 1): scale_percent of the image, or
    (0 = auto) the detector's input size on the longest side."""
    s = scale_percent / 100.0 if scale_percent > 0 else float(input_size) / max(w, h)
    return min(1.0, s)


def place(objects, s, depth, K, ignore=(), percentile=20.0, units=1.0):
    """Service objects (boxes in the sent image, scale s) -> full-resolution boxes + 3D point and size from the raw
    depth image (camera image size, units = metres per pixel unit; None = no 3D). Ignored classes are dropped unless
    the object is the target."""
    out = []
    for o in objects:
        if o["name"].lower() in ignore and not o["target"]:
            continue
        o = dict(o, box=[round(v / s, 1) for v in o["box"]], xyz=None, size=None)
        r = G.box_3d(K, depth, o["box"], percentile, units) if depth is not None else None
        if r is not None:
            o["xyz"], o["size"], o["depth_points"] = [round(v, 3) for v in r[0]], [round(v, 3) for v in r[1]], r[2]
        out.append(o)
    return out


def object_image(img, box, mask_png=None, pad=0.1, max_side=256, quality=85):
    """The object's image: box (x1, y1, x2, y2, its pixels) plus pad of its size on each side, at most max_side px
    long -> (JPEG base64, its mask as PNG 0 / 255 base64 of the same size or None, sharpness: the variance of the
    Laplacian of that image; below ~60 it is blurry or dark, see object_store.Params.sharp_enough). mask_png: the service's
    "mask_crop" (the same region at the size the service saw)."""
    import cv2
    h, w = img.shape[:2]
    x1, y1, x2, y2 = box
    px, py = pad * (x2 - x1), pad * (y2 - y1)
    xa, ya = int(max(0, x1 - px)), int(max(0, y1 - py))
    xb, yb = int(min(w, x2 + px)), int(min(h, y2 + py))
    crop = img[ya:max(yb, ya + 1), xa:max(xb, xa + 1)]
    k = min(1.0, max_side / float(max(crop.shape[:2])))
    if k < 1.0:
        crop = cv2.resize(crop, (max(1, int(crop.shape[1] * k)), max(1, int(crop.shape[0] * k))), interpolation=cv2.INTER_AREA)
    jpg = base64.b64encode(cv2.imencode(".jpg", crop, [cv2.IMWRITE_JPEG_QUALITY, quality])[1].tobytes()).decode()
    sharpness = round(float(cv2.Laplacian(cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY), cv2.CV_64F).var()), 1)
    if not mask_png:
        return jpg, None, sharpness
    m = cv2.imdecode(np.frombuffer(base64.b64decode(mask_png), np.uint8), cv2.IMREAD_GRAYSCALE)
    m = cv2.resize(m, (crop.shape[1], crop.shape[0]), interpolation=cv2.INTER_NEAREST)
    return jpg, base64.b64encode(cv2.imencode(".png", m)[1].tobytes()).decode(), sharpness


def unpack(b64):
    """An embedding as the service sends it (512 float16, base64) -> float32 vector, or None."""
    return np.frombuffer(base64.b64decode(b64), np.float16).astype(np.float32) if b64 else None


def tracked(doc):
    """The tracker's target with a 3D point in a /perception/objects message, else None."""
    return next((o for o in (doc or {}).get("objects", []) if o["target"] and o["xyz"]), None)


def select_request(doc, cls, distance, max_dist=1.0):
    """The /perception/target/select request for an object of yolo_cmd_bridge's 'list' (class cls). The 'list' comes
    from /yolo_detections_3d, which has no box, and is older than doc (the last /perception/objects message): the same
    object is the one of that class in doc nearest to it, within max_dist m. distance(xyz) gives how far a camera point
    of doc is from the 'list' object (in the map frame, so the robot's motion since the 'list' does not count). Its box
    and the frame's stamp let the service find it again in that frame. None when it is not there."""
    near = [(distance(o["xyz"]), o) for o in (doc or {}).get("objects", []) if o["xyz"] and o["name"] == cls]
    d, o = min(near, key=lambda t: t[0], default=(None, None))
    if o is None or d > max_dist:
        return None
    return {"box": o["box"], "stamp": doc["stamp"], "name": cls}


def mask_label(mask_png_b64, objects, w, h):
    """The service's label PNG (pixel = mask_index, at the sent size) -> uint8 h x w at full resolution, keeping only
    the masks of the objects kept by place(); None without masks."""
    import cv2
    if not mask_png_b64:
        return None
    small = cv2.imdecode(np.frombuffer(base64.b64decode(mask_png_b64), np.uint8), cv2.IMREAD_UNCHANGED)
    lut = np.zeros(256, np.uint8)
    for o in objects:
        if o.get("mask_index"):
            lut[o["mask_index"]] = o["mask_index"]
    return cv2.resize(lut[small], (w, h), interpolation=cv2.INTER_NEAREST)


def color_of(o):
    """Target red, untracked green, else a stable colour per track ID."""
    if o["target"]:
        return TARGET_COLOR
    if o["track_id"] is None:
        return UNTRACKED_COLOR
    return tuple(int(v) for v in np.random.RandomState(o["track_id"] * 7 + 3).randint(60, 255, 3))


def draw_debug(img, objects, label, title, width=None):
    """The camera frame (resized to width, if given) with masks tinted, boxes, '#ID class score distance', the target
    as a thick red box with a large label, and a title line. Returns a new BGR image."""
    import cv2
    f = 1.0 if width is None else min(1.0, width / float(img.shape[1]))
    if f < 1.0:
        size = (int(round(img.shape[1] * f)), int(round(img.shape[0] * f)))
        vis = cv2.resize(img, size, interpolation=cv2.INTER_AREA)
        label = cv2.resize(label, size, interpolation=cv2.INTER_NEAREST) if label is not None else None
        objects = [dict(o, box=[v * f for v in o["box"]]) for o in objects]
    else:
        vis = img.copy()
    colors = [color_of(o) for o in objects]
    if label is not None:   # one pass over the image for all masks: 50 % tint
        lut = np.zeros((256, 3), np.uint16)
        for o, c in zip(objects, colors):
            if o.get("mask_index"):
                lut[o["mask_index"]] = c
        sel = label > 0
        vis[sel] = ((vis[sel].astype(np.uint16) + lut[label[sel]]) >> 1).astype(np.uint8)
    fs, th = max(0.5, vis.shape[1] / 1600.0), max(1, int(round(vis.shape[1] / 800.0)))
    tgt = None
    for o, c in zip(objects, colors):
        if o["target"]:
            tgt = (o, c)
            continue
        text = ("#%d " % o["track_id"] if o["track_id"] is not None else "") + "%s %.2f" % (o["name"], o["score"])
        x1, y1, x2, y2 = [int(round(v)) for v in o["box"]]
        cv2.rectangle(vis, (x1, y1), (x2, y2), c, th)
        cv2.putText(vis, text, (x1, max(int(20 * fs), y1 - 6)), 0, 0.6 * fs, c, th, cv2.LINE_AA)
    if tgt is not None:
        o = tgt[0]
        x1, y1, x2, y2 = [int(round(v)) for v in o["box"]]
        cv2.rectangle(vis, (x1, y1), (x2, y2), (0, 0, 0), th * 7)
        cv2.rectangle(vis, (x1, y1), (x2, y2), TARGET_COLOR, th * 4)
        text = "TARGET #%d %s %.2f" % (o["track_id"], o["name"], o["score"]) + (" %.1fm" % o["xyz"][2] if o["xyz"] else "")
        (tw, tht), _ = cv2.getTextSize(text, 0, 1.3 * fs, 2 * th)
        ty = y1 - 10 if y1 - tht - 16 > 0 else y2 + tht + 16
        cv2.rectangle(vis, (x1, ty - tht - 8), (x1 + tw + 12, ty + 8), TARGET_COLOR, -1)
        cv2.putText(vis, text, (x1 + 6, ty), 0, 1.3 * fs, (255, 255, 255), 2 * th, cv2.LINE_AA)
    cv2.putText(vis, title + (" | TARGET #%d" % tgt[0]["track_id"] if tgt else " | no target"), (10, int(30 * fs)),
                0, 0.7 * fs, (255, 255, 255), th, cv2.LINE_AA)
    return vis
