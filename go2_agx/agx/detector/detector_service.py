#!/usr/bin/env python3
"""GPU detector service: a light per-frame detector + an optional tracker, behind one HTTP API on 127.0.0.1.
Runs in the Odin-perception venv (Python 3.10, CUDA) in the container odin-gpu; the ROS side (detector_node.py,
Python 3.8, container odin-agx) sends it frames. Started by start_yolo_gpu_agx.sh (process yolosvc):

  detector_service.py [DETECTOR [TRACKER [CAPTIONER]]]
    DETECTOR   yolov5 (default) | rfdetr | yoloe (open vocabulary) | none     see detectors.py (model files there)
    TRACKER    none (default) | iou | botsort | botsort_reid | sam2          see trackers.py
    CAPTIONER  none (default) | florence                                     see captioners.py

API. Images are raw BGR uint8 bytes with the header X-Shape: "h,w"; boxes are [x1, y1, x2, y2] in pixels of the image sent.
  GET  /health   "ok <detector> | <tracker> | <ms> ms/img (<n> images)"
  GET  /info     {"detector", "tracker", "prompted", "open_vocab", "names_version", "input_size", "names": {"0": "person", ...}}
  GET  /names    {"0": "person", ...}   (class id -> name, as the upstream /yolo_class_names)
  POST /detect?conf=0.25[&stamp=<s>][&track=0][&masks=1][&embed=1][&scale=<sent image / original>]
       -> {"ms", "names_version", "target": {"id", "visible"} | null,
           "objects": [{"box", "score", "cls", "name", "track_id" (null = not tracked), "target", "source",
                        "mask_index" (null = no mask)}],
           "mask_png": base64 PNG, only with masks=1}
       embed=1: an object seen for the first time (its track has not been embedded yet) also gets "embedding": its
       OpenCLIP appearance (embedder.py), 512 float16, base64. Only once per track: within a track the tracker
       already says it is the same object; detections without a track ID get none. With it, when the model gives
       the object a mask (YOLOE, SAM 2), "mask_crop": that mask over the box plus a 10 % border (the detector node
       crops the object's image the same way), PNG 0 / 255, base64.
       source "detector" for detections (score >= conf, or the target), "sam2" for the object SAM 2 follows.
       track=0: detections only, the tracker state is not touched (one-off images such as Florence-2 crops).
       masks=1: one 8-bit label image of the image sent, pixel = mask_index of the object there, 0 = none (masks from
       YOLOE and SAM 2).
  POST /target   JSON, one of:
       {"box": [x1, y1, x2, y2], "stamp": <s>[, "cls": <id>]}  the track overlapping the box in the frame closest to
                                                               stamp (prompted tracker: starts on that box and frame)
           box in pixels of the image sent, or with "box_scale": "full" in pixels of the original image (converted
           with the scale that frame was sent with)
       {"name": "person"}                                      the most confident current track of that class (or
                                                               the next one that appears)
       Selecting with a class (cls, or a name) also makes it the class to follow: when the target is lost, the best
       detection of that class (score >= ACQUIRE_CONF) becomes the target again after REACQUIRE_FRAMES frames.
       {"track_id": <id>}  |  {"clear": true}
       -> {"ok", "target", "detail"}
  POST /classes  JSON {"names": ["chair", "fire extinguisher"]} (replace), {"add": [...]}, {"remove": [...]}
       open-vocabulary detectors only (yoloe). Class ids change, so the tracker and the target are reset.
       -> {"ok", "names", "names_version", "detail"}
  POST /embed_text  JSON {"text": "a red chair"} -> {"embedding": the same 512 float16, base64}: dot product with an
       object's embedding = how well the text describes it
  POST /caption  body: an object's image (JPEG) -> {"caption": text or null, "error"?}: the captioner's description
       (not on the model thread: Florence-2 runs in its own service)
  POST /infer?conf=0.25[&iou=0.45]   the older yolo_gpu_service.py call, kept for its clients (dev's ROS 2 port
       ros2_ws/src/go2_agx_ros2/yolo_detector.py): body = the (letterboxed) image -> JSON [[x1, y1, x2, y2, score, cls], ...] in its pixels.
       Detections only: no tracker, no target, no masks (iou is ignored, the detector does its own NMS).
"""
import base64
import collections
import concurrent.futures
import json
import sys
import time
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

from captioners import make_captioner
from detectors import make_detector
from embedder import Embedder
from trackers import iou_matrix, make_tracker

PORT = 8750
HISTORY_SEC = 5.0       # recent frames kept to place a target box given with an older time stamp (e.g. Florence-2)
# Following a target picked with a class: that class is detected down to FOCUS_CONF (the detectors score a suitcase or a
# far chair well below the usual 0.25), and after REACQUIRE_FRAMES frames without the target the best detection of the
# class (score >= ACQUIRE_CONF) becomes the target again.
FOCUS_CONF, ACQUIRE_CONF, REACQUIRE_FRAMES = 0.1, 0.2, 5


class Pipeline:
    def __init__(self, detector, tracker, captioner="none"):
        t0 = time.time()
        self.det = make_detector(detector)
        self.trk = make_tracker(tracker)
        self.emb = Embedder()
        self.cap = make_captioner(captioner)
        self.embedded = set()                 # (source, track ID) already embedded: each track once
        self.history = collections.deque()    # {"stamp", "objects" (tracked ones), "img" (prompted trackers only)}
        self.target = None                    # {"id", "visible"}
        self.want = None                      # class id to follow: re-acquired on its own after a loss (None = off)
        self.prompt_name = "object"           # name of an object a prompted tracker follows outside the detector's classes
        self.lost = 0                         # frames since the target was last visible
        self.names_version = 0                # bumped when an open-vocabulary detector gets new classes
        self.stats = {"n": 0, "ms": 0.0}
        print("Detector service: %s | tracker %s | captioner %s | loaded in %.1f s" % (self.det.desc, self.trk.desc, self.cap.name,
                                                                                    time.time() - t0),
              flush=True)

    def info(self):
        return {"detector": self.det.desc, "tracker": self.trk.name, "captioner": self.cap.name, "prompted": self.trk.prompted,
                "open_vocab": self.det.open_vocab, "names_version": self.names_version,
                "input_size": self.det.input_size, "names": {str(k): v for k, v in self.det.names.items()}}

    def set_classes(self, req):
        if not self.det.open_vocab:
            return {"ok": False, "names": list(self.det.names.values()), "names_version": self.names_version,
                    "detail": "%s has fixed classes (use DETECTOR=yoloe for text classes)" % self.det.desc}
        cur = list(self.det.names.values())
        if "names" in req:
            new = list(req["names"])
        else:
            new = [n for n in cur if n not in set(req.get("remove", []))] + [n for n in req.get("add", []) if n not in cur]
        t = time.time()
        names = self.det.set_classes(new)
        self.trk.reset()                      # class ids changed meaning: old tracks and the target are void
        self.embedded.clear()                 # ...and track IDs start again
        self.target, self.want, self.history = None, None, collections.deque()
        self.names_version += 1
        names = list(names.values())
        return {"ok": True, "names": names, "names_version": self.names_version,
                "detail": "now looking for: %s (%.1f s)" % (", ".join(names), time.time() - t)}

    def health(self):
        return "ok %s | %s | %.0f ms/img (%d images)" % (self.det.desc, self.trk.desc, self.stats["ms"], self.stats["n"])

    def _name(self, c):
        return self.det.names.get(int(c), "cls%d" % int(c)) if int(c) >= 0 else self.prompt_name

    def _obj(self, box, score, cls, tid, source):
        return {"box": [round(float(v), 1) for v in box], "score": round(float(score), 3), "cls": int(cls),
                "name": self._name(cls), "track_id": None if tid < 0 else int(tid),
                "target": bool(self.target and tid >= 0 and tid == self.target["id"]), "source": source}

    def _tick(self, t0):
        """Count one image and update the running ms/img; returns this image's ms."""
        ms = (time.time() - t0) * 1000
        self.stats["n"] += 1
        self.stats["ms"] = ms if self.stats["n"] == 1 else 0.9 * self.stats["ms"] + 0.1 * ms
        return ms

    # ------------------------------------------------------------------ per frame
    def infer(self, img, conf):
        """The older /infer answer: [[x1, y1, x2, y2, score, cls], ...] in the pixels of img, detections only."""
        t = time.time()
        boxes, scores, cls, _ = self.det.detect(img, conf)
        self._tick(t)
        return [[round(float(v), 2) for v in b] + [round(float(s), 4), int(c)] for b, s, c in zip(boxes, scores, cls)]

    def embed_text(self, req):
        return {"embedding": pack(self.emb.text(str(req.get("text", ""))))}

    def detect(self, img, conf, stamp=None, track=True, masks=False, scale=1.0, embed=False):
        t = time.time()
        track = track and self.trk.name != "none"
        want = self.want if track else None
        dconf = min([conf] + [v for v in (self.trk.det_conf if track else None,
                                          FOCUS_CONF if want is not None else None) if v])
        boxes, scores, cls, dmasks = self.det.detect(img, dconf)
        if dmasks is None:
            dmasks = [None] * len(boxes)
        k = None
        if want is not None and self.trk.prompted and not self.trk.has_target:   # SAM 2 starts on its own
            k = self._best(boxes, scores, cls, np.zeros(len(boxes)))
        if k is not None:
            tid = self.trk.start(img, boxes[k], int(cls[k]))
            self.target, self.lost = {"id": tid, "visible": True}, 0
            ids, extra = np.full(len(boxes), -1), [{"id": tid, "box": boxes[k], "score": scores[k], "cls": cls[k]}]
        elif track:
            ids, extra = self.trk.update(img, boxes, scores, cls)
        else:
            ids, extra = np.full(len(boxes), -1), []
        if track and self.trk.prompted and not self.trk.has_target:
            self.target = None                # SAM 2 dropped the object
        if want is not None and not self.trk.prompted and (self.target is None or self.lost >= REACQUIRE_FRAMES):
            k = self._best(boxes, scores, cls, ids)
            if k is not None:
                self.target, self.lost = {"id": int(ids[k]), "visible": True}, 0
        objs, mlist = [], []
        for b, s, c, i, m in zip(boxes, scores, cls, ids, dmasks):
            if s >= conf or (want is not None and int(c) == want and s >= FOCUS_CONF) \
                    or (self.target and i == self.target["id"]):
                objs.append(self._obj(b, s, c, i, "detector"))
                mlist.append(m)
        for e in extra:
            objs.append(self._obj(e["box"], e["score"], e["cls"], e["id"], self.trk.name))
            mlist.append(e.get("mask"))
        if track:
            self._remember(stamp if stamp is not None else time.time(), objs, img, scale)
            if self.target is not None:
                self.target["visible"] = any(o["target"] for o in objs)
                self.lost = 0 if self.target["visible"] else self.lost + 1
        res = {"names_version": self.names_version, "target": dict(self.target) if self.target else None, "objects": objs}
        for n, (o, m) in enumerate(zip(objs, mlist)):
            o["mask_index"] = n + 1 if m is not None and n < 255 else None
        if masks and any(o["mask_index"] for o in objs):   # the label image only when asked for and not empty
            label = np.zeros(img.shape[:2], np.uint8)
            for o, m in zip(objs, mlist):
                if o["mask_index"]:
                    label[np.asarray(m, bool)] = o["mask_index"]
            res["mask_png"] = base64.b64encode(cv2.imencode(".png", label)[1].tobytes()).decode()
        new = [(o, m) for o, m in zip(objs, mlist)
               if embed and o["track_id"] is not None and (o["source"], o["track_id"]) not in self.embedded]
        if new:
            for (o, m), v in zip(new, self.emb.images(img, [o["box"] for o, _ in new])):
                o["embedding"] = pack(v)
                self.embedded.add((o["source"], o["track_id"]))
                if m is not None:
                    o["mask_crop"] = mask_crop(m, o["box"])
        res["ms"] = round(self._tick(t), 1)
        return res

    def _best(self, boxes, scores, cls, ids):
        """Index of the most confident detection of the wanted class (tracked, unless the tracker is prompted) with
        score >= ACQUIRE_CONF, or None."""
        ok = [k for k in range(len(boxes)) if int(cls[k]) == self.want and scores[k] >= ACQUIRE_CONF
              and (self.trk.prompted or ids[k] >= 0)]
        return max(ok, key=lambda k: scores[k]) if ok else None

    def _remember(self, stamp, objs, img, scale):
        self.history.append({"stamp": stamp, "scale": scale, "objects": [o for o in objs if o["track_id"] is not None],
                             "img": img if self.trk.keeps_frames else None})
        while self.history and self.history[-1]["stamp"] - self.history[0]["stamp"] > HISTORY_SEC:
            self.history.popleft()

    # ------------------------------------------------------------------ target selection
    def _set(self, tid, detail):
        self.target, self.lost = {"id": int(tid), "visible": False}, 0
        return {"ok": True, "target": int(tid), "detail": detail}

    def select(self, req):
        fail = lambda detail: {"ok": False, "target": None, "detail": detail}
        if req.get("clear"):
            self.target = self.want = None
            self.prompt_name = "object"
            if self.trk.prompted:
                self.trk.reset()
            return {"ok": True, "target": None, "detail": "target cleared"}
        if self.trk.name == "none":
            return fail("no tracker running (TRACKER=none)")
        if "cls" in req and int(req["cls"]) >= 0:
            self.want = int(req["cls"])
        elif "name" in req:
            ids = [k for k, v in self.det.names.items() if v.lower() == str(req["name"]).lower()]
            self.want = ids[0] if ids else None
        if "box" not in req and self.trk.prompted:
            if self.want is not None and "track_id" not in req:   # SAM 2 starts on the next detection of the class
                self.trk.reset()
                self.target = None
                return {"ok": True, "target": None, "detail": "%s starts on the next %s detected" % (
                    self.trk.name, self.det.names[self.want])}
            return fail("tracker %s needs a box or a class name" % self.trk.name)
        if "track_id" in req:
            return self._set(req["track_id"], "target = track %d" % int(req["track_id"]))
        if "name" in req and "box" not in req:
            name = str(req["name"]).lower()
            cands = [o for o in (self.history[-1]["objects"] if self.history else []) if o["name"].lower() == name]
            if not cands:
                if self.want is not None:
                    return {"ok": True, "target": None, "detail": "following the next %s that appears" % name}
                return fail("no %s tracked in the last frame" % name)
            best = max(cands, key=lambda o: o["score"])
            return self._set(best["track_id"], "target = track %d (%s %.2f)" % (best["track_id"], name, best["score"]))
        if "box" not in req:
            return fail("give box, name, track_id or clear")
        if not self.history:
            return fail("no frames tracked yet")
        box, stamp = np.asarray(req["box"], np.float32), req.get("stamp")
        h = min(self.history, key=lambda e: abs(e["stamp"] - stamp)) if stamp else self.history[-1]
        dt = abs(h["stamp"] - stamp) if stamp else 0.0
        if req.get("box_scale") == "full":
            box = box * h["scale"]
        if self.trk.prompted:
            self.prompt_name = str(req.get("name") or "object")   # e.g. the Florence-2 phrase, when not a detector class
            tid = self.trk.start(h["img"], box, -1 if self.want is None else self.want)
            return self._set(tid, "%s started on the box (frame %.2f s from stamp)" % (self.trk.name, dt))
        if not h["objects"]:
            return fail("no tracks in the frame %.2f s from stamp" % dt)
        ious = iou_matrix(box[None], [o["box"] for o in h["objects"]])[0]
        if self.want is not None:   # prefer the same class when the caller gave one (cls or name)
            ious = ious * np.array([1.0 if o["cls"] == self.want else 0.5 for o in h["objects"]])
        k = int(np.argmax(ious))
        if ious[k] < 0.3:
            return fail("no track overlaps the box (best IoU %.2f, frame %.2f s from stamp)" % (ious[k], dt))
        tid = h["objects"][k]["track_id"]
        return self._set(tid, "target = track %d (IoU %.2f, frame %.2f s from stamp)" % (tid, ious[k], dt))


# All model work runs on ONE long-lived thread: Ultralytics (YOLOE) sets its predictor up again on every new thread
# (~1 s), and the HTTP server answers each request on a new thread. CUDA state stays on one thread for the others too.
def mask_crop(mask, box, pad=0.1):
    """An object's mask (bool, image size) over its box plus pad of its size on each side (the region of
    perception_core.perception.object_image) -> PNG 0 / 255, base64."""
    h, w = mask.shape[:2]
    x1, y1, x2, y2 = box
    px, py = pad * (x2 - x1), pad * (y2 - y1)
    xa, ya, xb, yb = int(max(0, x1 - px)), int(max(0, y1 - py)), int(min(w, x2 + px)), int(min(h, y2 + py))
    m = np.asarray(mask, bool)[ya:max(yb, ya + 1), xa:max(xb, xa + 1)]
    return base64.b64encode(cv2.imencode(".png", m.astype(np.uint8) * 255)[1].tobytes()).decode()


def pack(vec):
    """Embedding -> float16 bytes, base64 (perception_core.perception.unpack reads it)."""
    return base64.b64encode(np.asarray(vec, np.float16).tobytes()).decode()


MODEL_THREAD = concurrent.futures.ThreadPoolExecutor(max_workers=1, thread_name_prefix="model")


def on_model_thread(fn, *a, **k):
    return MODEL_THREAD.submit(fn, *a, **k).result()


def serve(pipe, port):
    class H(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *a):
            pass

        def _send(self, code, body, ctype="application/json"):
            body = (body if isinstance(body, str) else json.dumps(body)).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _body(self):
            return self.rfile.read(int(self.headers.get("Content-Length", "0")))

        def _image(self):   # read straight into a writable buffer (trackers may write into the image): no extra copy
            h, w = [int(v) for v in self.headers.get("X-Shape", "").split(",")]
            buf = bytearray(int(self.headers.get("Content-Length", "0")))
            view, got = memoryview(buf), 0
            while got < len(buf):
                n = self.rfile.readinto(view[got:])
                if not n:
                    raise ValueError("short image body")
                got += n
            return np.frombuffer(buf, np.uint8).reshape(h, w, 3)

        def do_GET(self):
            p = urllib.parse.urlparse(self.path).path
            if p == "/health":
                return self._send(200, pipe.health(), "text/plain")
            if p == "/info":
                return self._send(200, pipe.info())
            if p == "/names":
                return self._send(200, pipe.info()["names"])
            self._send(404, {})

        def do_POST(self):
            u = urllib.parse.urlparse(self.path)
            q = {k: v[0] for k, v in urllib.parse.parse_qs(u.query).items()}
            try:
                if u.path == "/detect":
                    img = self._image()
                    stamp = float(q["stamp"]) if q.get("stamp") else None
                    return self._send(200, on_model_thread(pipe.detect, img, float(q.get("conf", 0.25)), stamp, q.get("track", "1") != "0",
                                                       q.get("masks", "0") == "1", float(q.get("scale", 1.0)),
                                                       q.get("embed", "0") == "1"))
                if u.path == "/target":
                    return self._send(200, on_model_thread(pipe.select, json.loads(self._body() or b"{}")))
                if u.path == "/caption":
                    try:
                        return self._send(200, {"caption": pipe.cap.caption(self._body())})
                    except Exception as e:   # e.g. the Florence-2 service is not running: the map retries later
                        return self._send(200, {"caption": None, "error": "%s: %s" % (type(e).__name__, e)})
                if u.path == "/embed_text":
                    return self._send(200, on_model_thread(pipe.embed_text, json.loads(self._body() or b"{}")))
                if u.path == "/classes":
                    return self._send(200, on_model_thread(pipe.set_classes, json.loads(self._body() or b"{}")))
                if u.path == "/infer":
                    return self._send(200, on_model_thread(pipe.infer, self._image(), float(q.get("conf", 0.25))))
                self._send(404, {})
            except Exception as e:   # never kill the service on one bad request
                self._send(500, {"error": "%s: %s" % (type(e).__name__, e)})

    print("listening on 127.0.0.1:%d" % port, flush=True)
    ThreadingHTTPServer(("127.0.0.1", port), H).serve_forever()


if __name__ == "__main__":
    a = sys.argv[1:] + [None, None, None]
    serve(on_model_thread(Pipeline, a[0] or "yolov5", a[1] or "none", a[2] or "none"), PORT)
