"""Who is this person: appearance matching for the people the detector sees (pure logic, no ROS, no model).

Someone asks the robot to follow a named person and sends that person's enrolled appearance vectors (the gallery).
While that target is set, the detector cuts out the people in view, a worker embeds some of them
(`person_reid`, OSNet-AIN, 512-D) and `ReidWorker` decides which one is the target: the best score over the
threshold that also beats the next person in view by a margin (a stranger in similar clothes is the usual mistake;
see packages/person_reid/README.md). The answer is attached to that person's detection, so the tracker carries it
on the person's track.

Embedding costs tens of ms a crop on the robot's CPU (about 85 ms measured on the G1 with OpenCV's dnn), so the
worker does at most `max_crops` every `period_s`, the persons nobody has looked at recently first, and the
detector never waits for it. A tag stays valid for `ttl_s`; it is looked up by the overlap of the boxes.
"""
from __future__ import annotations

import threading
import time

import numpy as np

MATCH_THRESHOLD = 0.65   # person_reid.MATCH_THRESHOLD (the first lock)
MATCH_MARGIN = 0.05      # person_reid.MATCH_MARGIN
MIN_CROP_PX = 40         # a person smaller than this (high or wide) says nothing about their clothes
MIN_IOU = 0.4            # a tag belongs to the detection whose box overlaps the tagged one this much


def iou(a, b) -> float:
    """Overlap of two boxes (x1, y1, x2, y2)."""
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


def decide(scores: list[float], threshold: float = MATCH_THRESHOLD, margin: float = MATCH_MARGIN) -> int | None:
    """Index of the person who is the target among those scored, or None: the best must reach the threshold and,
    when there is another person, beat them by the margin."""
    if not scores:
        return None
    best = max(range(len(scores)), key=lambda i: scores[i])
    if scores[best] < threshold:
        return None
    rest = [s for i, s in enumerate(scores) if i != best]
    if rest and scores[best] - max(rest) < margin:
        return None
    return best


def best_score(gallery: np.ndarray, emb: np.ndarray) -> float:
    """Best cosine similarity of one embedding against the gallery rows (all L2-normalised)."""
    return float(np.max(gallery @ emb)) if len(gallery) else -1.0


def parse_target(doc: dict, model_id: str) -> tuple[str, np.ndarray]:
    """{"name", "model_id", "gallery": [base64 float32 x 512, ...]} -> (name, (M, 512) L2-normalised). Raises ValueError
    with the reason: nothing is matched with vectors made by another model."""
    import base64

    name = str(doc.get("name") or "").strip()
    if not name:
        raise ValueError("the target has no name")
    if doc.get("model_id") != model_id:
        raise ValueError(f"the gallery was made by {doc.get('model_id')!r}, this robot's model is {model_id!r}")
    rows = []
    for b in doc.get("gallery") or []:
        v = np.frombuffer(base64.b64decode(b), dtype="<f4").astype(np.float32)
        if v.size != 512:
            raise ValueError(f"an embedding has {v.size} values, not 512")
        rows.append(v / max(float(np.linalg.norm(v)), 1e-12))
    if not rows:
        raise ValueError(f"{name} has no appearance vectors")
    return name, np.stack(rows)


class ReidWorker:
    """Embeds and judges the people the detector hands over; `tag(box)` answers from the latest judgement.

    embed(crops_bgr) -> (N, 512) L2-normalised; it is only called from the worker thread."""

    def __init__(self, embed, period_s: float = 0.5, max_crops: int = 2, ttl_s: float = 1.5, clock=time.monotonic):
        self.embed, self.period_s, self.max_crops, self.ttl_s, self.clock = embed, period_s, max_crops, ttl_s, clock
        self.name = ""
        self.gallery = np.zeros((0, 512), np.float32)
        self._tags: list[tuple[tuple, str, float, float]] = []   # (box, name or "", score, when)
        self._job = None
        self._due = 0.0
        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._stop = False
        self.last_ms = 0.0
        self.error = ""
        self._thread = threading.Thread(target=self._run, daemon=True, name="person-reid")
        self._thread.start()

    @property
    def active(self) -> bool:
        return bool(self.name)

    def set_target(self, name: str, gallery: np.ndarray) -> None:
        with self._lock:
            self.name, self.gallery, self._tags, self._job = name, gallery, [], None

    def clear(self) -> None:
        self.set_target("", np.zeros((0, 512), np.float32))

    def close(self) -> None:
        self._stop = True
        self._wake.set()

    # -- the detector's side (every frame, cheap) -------------------------------------------------------------------
    def tag(self, box) -> tuple[str, float] | None:
        """(name or "", score) for the detection at `box`: the target's name when the judgement said they are it."""
        now = self.clock()
        with self._lock:
            best = None
            for b, name, score, when in self._tags:
                if now - when <= self.ttl_s:
                    o = iou(box, b)
                    if o >= MIN_IOU and (best is None or o > best[0]):
                        best = (o, name, score)
        return (best[1], best[2]) if best else None

    def submit(self, img, boxes) -> None:
        """The people of this frame (boxes in pixels). Takes the crops only when the worker is free and due."""
        now = self.clock()
        with self._lock:
            if not self.name or self._job is not None or now < self._due:
                return
        h, w = img.shape[:2]
        cands = []
        for box in boxes:
            x1, y1, x2, y2 = (int(max(0, min(v, lim))) for v, lim in zip(box, (w, h, w, h)))
            if x2 - x1 >= MIN_CROP_PX // 2 and y2 - y1 >= MIN_CROP_PX:
                cands.append(((x1, y1, x2, y2), self.tag(box) is not None))
        cands.sort(key=lambda c: (c[1], -(c[0][2] - c[0][0]) * (c[0][3] - c[0][1])))   # unlooked-at first, then the largest
        chosen = cands[: self.max_crops]
        if not chosen:
            return
        crops = [np.ascontiguousarray(img[y1:y2, x1:x2]) for (x1, y1, x2, y2), _ in chosen]
        with self._lock:
            if self._job is None:
                self._job = ([c[0] for c in chosen], crops, self.name, self.gallery)
        self._wake.set()

    # -- the worker --------------------------------------------------------------------------------------------------
    def _run(self) -> None:
        while not self._stop:
            self._wake.wait(0.5)
            self._wake.clear()
            with self._lock:
                job = self._job
            if job is None:
                continue
            boxes, crops, name, gallery = job
            t = time.monotonic()
            try:
                embs = self.embed(crops)
            except Exception as e:  # noqa: BLE001  (a bad crop or a model error must not kill the worker)
                self.error = str(e)
                embs = None
            self.last_ms = (time.monotonic() - t) * 1000.0 / max(1, len(crops))
            with self._lock:
                if embs is not None and self.name == name and self._job is job:
                    scores = [best_score(gallery, e) for e in embs]
                    win = decide(scores)
                    when = self.clock()
                    self._tags = [t_ for t_ in self._tags if when - t_[3] <= self.ttl_s
                                  and not any(iou(t_[0], b) >= MIN_IOU for b in boxes)]
                    self._tags += [(b, name if i == win else "", s, when) for i, (b, s) in enumerate(zip(boxes, scores))]
                self._job = None
                self._due = self.clock() + self.period_s

