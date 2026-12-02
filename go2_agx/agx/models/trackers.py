#!/usr/bin/env python3
"""Trackers for the GPU detector service (detector_service.py), one interface for all:

    trk = make_tracker("none" | "iou" | "botsort" | "botsort_reid" | "sam2")
    ids, extra = trk.update(img_bgr, boxes, scores, cls)
        ids    track ID of each detection (N ints, -1 = not tracked)
        extra  objects the tracker follows that are not detections: [{"id", "box", "score", "cls", "mask"}] (sam2 only;
               mask = bool array of the image size)
    trk.reset()

Two kinds (trk.prompted):
  * detection trackers (iou, botsort, botsort_reid): give an ID to every detection and keep it across frames.
    The service picks a target among their tracks (by a box, e.g. from Florence-2, a class name or a track ID).
  * prompted trackers (sam2): follow ONE object given by a box (trk.start(img, box, cls)), whatever its class,
    even if the detector does not know it. update() returns it in extra; ids are all -1.

  none          no tracking (detections only)
  iou           greedy IoU association per class, no dependencies (default for tracking)
  botsort       BoT-SORT with camera-motion compensation (BoxMOT, AGPL-3.0: check before product use)
  botsort_reid  BoT-SORT + OSNet x0.25 appearance embeddings (TensorRT engine ~/odin_test/models/osnet_x0_25_msmt17_fp16.engine)
  sam2          SAM 2.1 tiny on a box prompt, with its video memory, at 512 px (~4x less compute than SAM 2's 1024)
                (checkpoint ~/odin_test/models/sam2.1_hiera_tiny.pt). Detector boxes of the same class confirm and
                re-anchor it; see SAM2Tracker
"""
import contextlib
import os

import cv2
import numpy as np

from models.detectors import IMAGENET_MEAN, IMAGENET_STD, MODELS


def iou_matrix(a, b):
    """a: N x 4, b: M x 4 (x1, y1, x2, y2) -> N x M IoU."""
    a, b = np.asarray(a, np.float32).reshape(-1, 4), np.asarray(b, np.float32).reshape(-1, 4)
    if not len(a) or not len(b):
        return np.zeros((len(a), len(b)), np.float32)
    x1 = np.maximum(a[:, None, 0], b[None, :, 0])
    y1 = np.maximum(a[:, None, 1], b[None, :, 1])
    x2 = np.minimum(a[:, None, 2], b[None, :, 2])
    y2 = np.minimum(a[:, None, 3], b[None, :, 3])
    inter = np.clip(x2 - x1, 0, None) * np.clip(y2 - y1, 0, None)
    area = lambda r: (r[:, 2] - r[:, 0]) * (r[:, 3] - r[:, 1])
    return inter / np.maximum(area(a)[:, None] + area(b)[None, :] - inter, 1e-6)


class Tracker:
    name = desc = "none"   # desc: one line for logs / /health
    has_target = True     # prompted trackers: False once the object is lost (the service then drops the target)
    prompted = False     # True: follows one object given by start(); False: tracks every detection
    keeps_frames = False  # True: the service keeps recent frames so start() can use the frame of an old box
    det_conf = None       # detector threshold the tracker wants (BoT-SORT also uses low-score boxes); None = same

    def update(self, img, boxes, scores, cls):
        return np.full(len(boxes), -1, np.int64), []

    def reset(self):
        pass

    def start(self, img, box, cls=-1):
        raise NotImplementedError("tracker %s is not prompted" % self.name)


class IoUTracker(Tracker):
    """Greedy IoU association, same class only. Cheap and dependency-free; fine at 10 Hz for walking speeds."""
    name = desc = "iou"

    def __init__(self, min_iou=0.3, max_lost=20, min_score=0.3):
        self.min_iou, self.max_lost, self.min_score = min_iou, max_lost, min_score
        self.reset()

    def reset(self):
        self.tracks, self.next_id = {}, 1   # id -> {"box", "cls", "lost"}

    def update(self, img, boxes, scores, cls):
        ids = list(self.tracks)
        tb = np.array([self.tracks[i]["box"] for i in ids], np.float32).reshape(-1, 4)
        m = iou_matrix(tb, boxes)
        if m.size:
            m[np.array([self.tracks[i]["cls"] for i in ids])[:, None] != np.asarray(cls)[None, :]] = 0
        used_t, used_d = set(), set()
        out = np.full(len(boxes), -1, np.int64)
        for flat in np.argsort(-m, axis=None):
            ti, di = np.unravel_index(flat, m.shape)
            if m[ti, di] < self.min_iou:
                break
            if ti in used_t or di in used_d:
                continue
            used_t.add(int(ti))
            used_d.add(int(di))
            self.tracks[ids[ti]].update(box=boxes[di], lost=0)
            out[di] = ids[ti]
        for ti, i in enumerate(ids):   # unmatched old tracks: lost one more frame
            if ti not in used_t:
                self.tracks[i]["lost"] += 1
                if self.tracks[i]["lost"] > self.max_lost:
                    del self.tracks[i]
        for di in range(len(boxes)):   # unmatched confident detections: new tracks
            if di not in used_d and scores[di] >= self.min_score:
                self.tracks[self.next_id] = {"box": boxes[di], "cls": int(cls[di]), "lost": 0}
                out[di] = self.next_id
                self.next_id += 1
        return out, []


class BotSortTracker(Tracker):
    """BoT-SORT (BoxMOT 26). Detections down to det_conf go in (BoT-SORT's second association uses low-score boxes)."""
    name = "botsort"
    det_conf = 0.1

    def __init__(self, reid=False, lost_frames=40):
        from boxmot import BotSort
        from boxmot.trackers.botsort.config import BotSortConfig
        self.name = self.desc = "botsort_reid" if reid else "botsort"
        # BoxMOT's defaults (first association and new tracks from 0.62) are tuned for pedestrian benchmarks: here a
        # suitcase or a far chair often scores 0.3-0.6 and would never get a track. Keep them near the service threshold.
        cfg = BotSortConfig(use_embeddings=reid, max_lost_frames=lost_frames, track_high_thresh=0.3,
                            new_track_thresh=0.35, det_thresh=0.3)
        reid_cfg = self._reid_cfg() if reid else None
        self._make = lambda: BotSort(cfg, reid=reid_cfg)
        self.reset()

    @staticmethod
    def _reid_cfg():
        from boxmot.reid.specs import ReIDConfig
        # JetPack's TensorRT is not on PyPI: BoxMOT's pip check for 'nvidia-tensorrt' would always fail
        import boxmot.reid.backends.tensorrt_backend as trt_backend
        trt_backend.require_reid_backend_requirements = lambda *a, **k: ()
        return ReIDConfig(os.path.join(MODELS, "osnet_x0_25_msmt17_fp16.engine"), device="cuda",
                          precision="fp32")   # engine I/O is fp32 (fp16 inside)

    def reset(self):
        self.trk = self._make()

    def update(self, img, boxes, scores, cls):
        dets = np.concatenate([np.asarray(boxes, np.float32).reshape(-1, 4), np.asarray(scores, np.float32).reshape(-1, 1),
                               np.asarray(cls, np.float32).reshape(-1, 1)], 1)
        res = np.asarray(self.trk.update(dets, img))
        res = res.reshape(-1, res.shape[1]) if res.ndim == 2 else np.zeros((0, 8))
        ids = np.full(len(dets), -1, np.int64)
        for r in res:   # rows: x1, y1, x2, y2, track id, conf, cls, index of the detection
            if 0 <= int(r[7]) < len(ids):
                ids[int(r[7])] = int(r[4])
        return ids, []


class SAM2Tracker(Tracker):
    """SAM 2.1 on a box prompt, one object at a time; start() again replaces it (new ID). SAM 2's video model runs one
    frame at a time (track_step) with a small memory bank (the prompt frame, the two latest re-anchor frames and the last
    16 frames), so it keeps the object's appearance across frames and reports when it is out of view (object score)."""
    name = "sam2"
    prompted = True
    keeps_frames = True
    det_conf = 0.1         # low-score detector boxes still confirm / re-anchor the object
    MAX_LOST = 30          # frames out of view before the object is dropped
    MAX_UNANCHORED = 50    # an object the detector knows is dropped after this many frames without a confirming box
    REANCHOR = 10          # re-prompt on the detector's box at most every N frames, when SAM 2's box drifts from it
    SIZE = 512             # the size SAM 2 works at, whatever image it gets

    def __init__(self):
        import torch
        import sam2.build_sam as bs
        self.torch = torch
        self.net = bs.build_sam2_video_predictor("configs/sam2.1/sam2.1_hiera_t.yaml",
                                                 os.path.join(MODELS, "sam2.1_hiera_tiny.pt"), device="cuda",
                                                 hydra_overrides_extra=["++model.image_size=%d" % self.SIZE])
        self.mean = torch.tensor(IMAGENET_MEAN, device="cuda").view(1, 3, 1, 1)
        self.std = torch.tensor(IMAGENET_STD, device="cuda").view(1, 3, 1, 1)
        self.desc = "SAM 2.1 tiny @%d" % self.SIZE
        self.next_id = 0
        self.reset()

    @property
    def has_target(self):
        return self.obj is not None

    def reset(self):
        self.obj = None   # {"id", "box", "cls", "lost", "free", "t", "last_anchor"}
        self.mem = None   # {"cond_frame_outputs": {t: out}, "non_cond_frame_outputs": {t: out}}

    @contextlib.contextmanager
    def _ctx(self):
        with self.torch.inference_mode(), self.torch.autocast("cuda", dtype=self.torch.bfloat16):
            yield

    def _features(self, img):
        x = cv2.resize(cv2.cvtColor(img, cv2.COLOR_BGR2RGB), (self.SIZE, self.SIZE), interpolation=cv2.INTER_LINEAR)
        x = self.torch.from_numpy(x).cuda().permute(2, 0, 1)[None].float().div_(255.0)
        _, feats, pos, sizes = self.net._prepare_backbone_features(self.net.forward_image((x - self.mean) / self.std))
        return feats, pos, sizes

    def _step(self, feats, shape, box=None, init=False):
        """One frame through SAM 2 with the memory bank; box = a prompt (makes it a conditioning frame).
        Returns the box of the object's largest mask blob (None when out of view) and the mask at the image size."""
        o, (h, w) = self.obj, shape
        pts = None
        if box is not None:
            k = self.torch.tensor([self.SIZE / w, self.SIZE / h], device="cuda")
            xy = self.torch.tensor(np.asarray(box, np.float32).reshape(1, 2, 2), device="cuda") * k
            pts = {"point_coords": xy, "point_labels": self.torch.tensor([[2, 3]], dtype=self.torch.int32, device="cuda")}
        out = self.net.track_step(frame_idx=o["t"], is_init_cond_frame=init, current_vision_feats=feats[0],
                                  current_vision_pos_embeds=feats[1], feat_sizes=feats[2], point_inputs=pts,
                                  mask_inputs=None, output_dict=self.mem, num_frames=1 << 30, run_mem_encoder=True)
        keep = {k_: out[k_] for k_ in ("maskmem_features", "maskmem_pos_enc", "pred_masks", "obj_ptr", "object_score_logits")}
        cond, non = self.mem["cond_frame_outputs"], self.mem["non_cond_frame_outputs"]
        (cond if pts is not None else non)[o["t"]] = keep
        while len(cond) > 3:   # the first prompt and the two latest re-anchors
            del cond[sorted(cond)[1]]
        for t in [t for t in non if t < o["t"] - 16]:   # the memory reads the last 6 frames, object pointers the last 15
            del non[t]
        if float(out["object_score_logits"].max()) <= 0:
            return None, None
        m = self.torch.nn.functional.interpolate(out["pred_masks"].float(), (h, w), mode="bilinear", align_corners=False)
        mask = self._largest_component((m[0, 0] > 0).cpu().numpy())
        return self._mask_box(mask), mask

    def start(self, img, box, cls=-1):
        self.next_id += 1
        self.obj = {"id": self.next_id, "box": [float(v) for v in box], "cls": int(cls), "lost": 0, "free": 0, "t": 0,
                    "last_anchor": 0}
        self.mem = {"cond_frame_outputs": {}, "non_cond_frame_outputs": {}}
        with self._ctx():
            self._step(self._features(img), img.shape[:2], box, init=True)
        return self.next_id

    @staticmethod
    def _mask_box(mask):
        cols, rows = np.flatnonzero(mask.any(0)), np.flatnonzero(mask.any(1))
        return [float(cols[0]), float(rows[0]), float(cols[-1]), float(rows[-1])] if len(cols) else None

    @staticmethod
    def _largest_component(mask):
        """Keep the biggest connected blob: stray pieces of background would stretch the box."""
        n, lab, stats, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8), connectivity=8)
        if n <= 2:
            return mask
        return lab == 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))

    def _detector_box(self, boxes, cls, ref):
        """The detector's box of the same class that overlaps ref most (IoU >= 0.3) and that IoU, or (None, IoU)."""
        o = self.obj
        same = np.flatnonzero(np.asarray(cls) == o["cls"]) if o["cls"] >= 0 and len(boxes) else []
        if not len(same):
            return None, 0.0
        ious = iou_matrix(np.asarray(ref, np.float32)[None], np.asarray(boxes)[same])[0]
        k = int(np.argmax(ious))
        return (np.asarray(boxes)[same[k]], float(ious[k])) if ious[k] >= 0.3 else (None, float(ious[k]))

    def update(self, img, boxes, scores, cls):
        """Follow the object one more frame. A detector box of the same object confirms it (and re-anchors SAM 2 when
        they disagree); after MAX_LOST frames out of view, or MAX_UNANCHORED frames without a confirming detector box
        (objects the detector knows), the object is dropped (the service then clears the target)."""
        none = np.full(len(boxes), -1, np.int64)
        o = self.obj
        if o is None:
            return none, []
        o["t"] += 1
        with self._ctx():
            feats = self._features(img)
            nb, mask = self._step(feats, img.shape[:2])
            det, iou = self._detector_box(boxes, cls, nb or o["box"])
            if det is not None and iou < 0.75 and o["t"] - o["last_anchor"] >= self.REANCHOR:
                o["t"] += 1   # re-prompt on the detector's box (a new conditioning frame of the same image)
                o["last_anchor"] = o["t"]
                nb, mask = self._step(feats, img.shape[:2], det)
        o["free"] = 0 if det is not None else o["free"] + 1
        if (o["cls"] >= 0 and o["free"] > self.MAX_UNANCHORED) or (nb is None and o["lost"] + 1 > self.MAX_LOST):
            self.reset()
            return none, []
        if nb is None:
            o["lost"] += 1
            return none, []
        o.update(box=nb, lost=0)
        return none, [{"id": o["id"], "box": nb, "score": 1.0, "cls": o["cls"], "mask": mask}]


TRACKERS = {
    "none": Tracker,
    "iou": IoUTracker,
    "botsort": lambda: BotSortTracker(reid=False),
    "botsort_reid": lambda: BotSortTracker(reid=True),
    "sam2": SAM2Tracker,
}


def make_tracker(kind):
    kind = kind or "none"
    if kind not in TRACKERS:
        raise ValueError("unknown tracker %r (choose from %s)" % (kind, ", ".join(TRACKERS)))
    return TRACKERS[kind]()
