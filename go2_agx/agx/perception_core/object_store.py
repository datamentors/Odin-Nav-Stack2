#!/usr/bin/env python3
"""Object store of the semantic map: detections in the map frame -> persistent objects with metadata.
Pure Python + numpy (Python 3.8+), no ROS: go2_agx/semantic_map/semantic_map_node.py feeds it; tests/test_object_store.py
checks it.

Adapted from go2-semantic-nav (https://github.com/yusufdxb/go2-semantic-nav, MIT License, Copyright (c) 2026 Yusuf
Guenena), ros2_ws/src/go2_scene_graph/go2_scene_graph/graph_store.py. Changes for our stack:
  - objects match by distance first, then label and OpenCLIP appearance (Params: same_look, other_look, position_weight)
  - a tracker's track ID is used first (same source + track ID seen recently = same object)
  - positions are a weighted running mean (score-weighted, capped so the object can still move), not a fixed EMA
  - integer IDs, sources, last box / track ID / distance kept as metadata; JSON output
  - "dynamic" classes (person, ...) expire after a short time; others stay (ttl 0 = forever); objects never confirmed
    (fewer than min_observations sightings) are forgotten after unconfirmed_ttl_s, so false positives do not pile up
  - all times are message stamps (seconds), never the wall clock, so bags and live data behave the same
"""
import math

import numpy as np


# OpenCLIP ViT-B/32 text-image cosine on our crops: the right object ~0.28-0.34, the others ~0.20-0.27
MIN_SIMILARITY = 0.26
NEAR_BEST = 0.05     # ...and appearance matches within this of the best one (the rest only look vaguely alike)
LABEL_BONUS = 0.1


class Params:
    def __init__(self, **kw):
        self.assoc_dist_m = 0.6         # max distance between a detection and an object to merge them
        # Appearance (OpenCLIP cosine of the crops; measured on the demo bag, 1 s apart: the same object 0.77-0.95,
        # another object of the same class 0.56-0.86, of another class 0.41-0.65). Position counts more (3D sensor).
        self.same_look = 0.85           # merge despite a different label (the detector flipping chair / couch)
        self.other_look = 0.6           # do not merge despite the same label (two different things side by side)
        self.position_weight = 0.7      # match score = w * closeness + (1 - w) * look
        self.track_memory_s = 3.0       # a (source, track ID) seen within this time keeps pointing at its object
        self.track_max_jump_m = 1.5     # ...unless the new position is farther than this from the object
        self.max_weight = 20.0          # cap of the accumulated weight: the position keeps following a moved object
        # An object's image (crop) is replaced by a later sighting's only while it is blurry or dark: variance of the
        # Laplacian below this (perception.object_image; on the demo bag the clearly bad crops scored < ~50, sharp ones
        # ~90 and up). The new image is then captioned again.
        self.sharp_enough = 60.0
        self.min_observations = 5       # objects seen fewer times are kept but not published (0.5 s at 10 Hz)
        self.unconfirmed_ttl_s = 10.0   # ...and forgotten when not seen again for this long
        self.ttl_s = 0.0                # forget published objects not seen for this long (0 = never)
        self.dynamic_classes = ("person", "dog", "cat")   # also as a word of a prompt label ("person sitting")
        self.dynamic_ttl_s = 10.0       # ...and dynamic classes after this long
        for k, v in kw.items():
            if not hasattr(self, k):
                raise ValueError("unknown parameter %s" % k)
            setattr(self, k, v)


class Observed:
    """How an object was observed, for estimating its uncertainty later: spread of the raw positions, distances, from
    how many directions (8 sectors of 45 deg around it), lidar points on it, detection scores."""

    def __init__(self):
        self.n, self.mean, self.m2 = 0, np.zeros(3), np.zeros(3)   # Welford over the raw positions
        self.dist_min, self.dist_sum, self.dist_n = None, 0.0, 0
        self.directions = set()
        self.points_sum, self.points_n, self.score_sum = 0, 0, 0.0

    def add(self, det):
        p = np.asarray(det["position"], np.float64)
        self.n += 1
        d = p - self.mean
        self.mean += d / self.n
        self.m2 += d * (p - self.mean)
        self.score_sum += det["score"]
        if det.get("distance") is not None:
            self.dist_min = det["distance"] if self.dist_min is None else min(self.dist_min, det["distance"])
            self.dist_sum += det["distance"]
            self.dist_n += 1
        if det.get("camera") is not None:   # the camera's map position when it saw the object
            a = math.atan2(p[1] - det["camera"][1], p[0] - det["camera"][0])
            self.directions.add(int((a + math.pi) // (math.pi / 4)) % 8)
        if det.get("depth_points") is not None:
            self.points_sum += det["depth_points"]
            self.points_n += 1

    def to_dict(self):
        r = lambda v, k=3: None if v is None else round(float(v), k)
        return {"position_std": [r(v) for v in np.sqrt(self.m2 / self.n)] if self.n > 1 else None,
                "distance_min": r(self.dist_min, 2), "distance_mean": r(self.dist_sum / self.dist_n, 2) if self.dist_n else None,
                "directions": len(self.directions), "depth_points_mean": r(self.points_sum / self.points_n, 1) if self.points_n else None,
                "score_mean": r(self.score_sum / self.n)}


def _unit(v):
    if v is None:
        return None
    v = np.asarray(v, np.float32)
    n = float(np.linalg.norm(v))
    return v / n if n > 0 else None


class SemanticObject:
    def __init__(self, oid, det, stamp):
        self.id = oid
        self.position = np.asarray(det["position"], np.float64)   # map frame, m
        self.weight = max(det["score"], 1e-3)
        self.size = list(det["size"]) if det.get("size") else None  # [width, height, depth] m (geometry.box_3d)
        self.embedding = _unit(det.get("embedding"))                 # OpenCLIP appearance, unit length, or None
        self.crop = det.get("crop")                                  # its image (JPEG, base64), or None: the first
        self.mask = det.get("mask")                                  # one, or a sharper one (Params.sharp_enough);
        self.sharpness = det.get("sharpness")                        # ...its instance mask (PNG) and sharpness
        self.map = None                                              # the map it was first seen on (ObjectStore)
        self.caption = None                                          # a captioner's description of its image
        self.caption_asked = None                                    # when it was last asked for (caller's clock)
        self.labels = {det["label"]: det["score"]}                   # label -> summed score (votes)
        self.label = det["label"]
        self.confidence = det["score"]
        self.observations = 1
        self.first_seen = self.last_seen = stamp
        self.sources = {det["source"]}
        self.observed = Observed()
        self.observed.add(det)
        self._set_last(det)

    def _set_last(self, det):
        self.last = {"source": det["source"], "track_id": det.get("track_id"), "box": det.get("box"),
                     "distance": det.get("distance"), "score": det["score"]}

    def update(self, det, stamp, p):
        w = max(det["score"], 1e-3)
        self.position = (self.position * self.weight + np.asarray(det["position"]) * w) / (self.weight + w)
        self.weight = min(self.weight + w, p.max_weight)
        if det.get("size"):
            self.size = det["size"] if self.size is None else [0.8 * a + 0.2 * b for a, b in zip(self.size, det["size"])]
        if det.get("crop") and (self.crop is None or (self.sharpness is not None and self.sharpness < p.sharp_enough
                                                      and (det.get("sharpness") or 0.0) > self.sharpness)):
            if self.crop is not None:   # a blurry image replaced by a sharper one: describe the new one
                self.caption = self.caption_asked = None
            self.crop, self.mask, self.sharpness = det["crop"], det.get("mask"), det.get("sharpness")
        self.observed.add(det)
        e = _unit(det.get("embedding"))
        if e is not None:   # running mean of the appearance, kept at unit length
            self.embedding = e if self.embedding is None else _unit(0.8 * self.embedding + 0.2 * e)
        self.labels[det["label"]] = self.labels.get(det["label"], 0.0) + det["score"]
        self.label = max(self.labels.items(), key=lambda kv: kv[1])[0]
        self.confidence = 0.7 * self.confidence + 0.3 * det["score"]
        self.observations += 1
        self.last_seen = max(self.last_seen, stamp)
        self.sources.add(det["source"])
        self._set_last(det)

    def to_dict(self):
        return {"id": self.id, "label": self.label, "labels": {k: round(v, 3) for k, v in self.labels.items()},
                "confidence": round(self.confidence, 3), "position": [round(float(v), 3) for v in self.position],
                "size": [round(v, 3) for v in self.size] if self.size else None, "observations": self.observations,
                "first_seen": self.first_seen, "last_seen": self.last_seen, "sources": sorted(self.sources), "map": self.map, "caption": self.caption,
                "sharpness": self.sharpness, "observed": self.observed.to_dict(), "last": self.last}


class ObjectStore:
    def __init__(self, params=None):
        self.p = params or Params()
        self.objects = {}        # id -> SemanticObject
        self.tracks = {}         # (source, track_id) -> (object id, last stamp)
        self.next_id = 1
        self.map_name = None     # the map in use (ONS2 /map_planner/map_file_name), recorded on each new object

    def ingest(self, det, stamp):
        """det: {"label", "score", "position" [x, y, z] (map), "source", optional "size", "track_id", "box",
        "distance", "embedding", "crop", "mask", "sharpness", "camera" [x, y] (map), "depth_points"}. Returns (object id, is_new)."""
        det = dict(det, label=str(det["label"]).strip().lower())
        oid = self._by_track(det, stamp) or self._match(det)
        if oid is None:
            oid, self.next_id = self.next_id, self.next_id + 1
            self.objects[oid] = SemanticObject(oid, det, stamp)
            self.objects[oid].map = self.map_name
            new = True
        else:
            self.objects[oid].update(det, stamp, self.p)
            new = False
        if det.get("track_id") is not None:
            self.tracks[(det["source"], det["track_id"])] = (oid, stamp)
        return oid, new

    def _by_track(self, det, stamp):
        if det.get("track_id") is None:
            return None
        hit = self.tracks.get((det["source"], det["track_id"]))
        if hit is None or hit[0] not in self.objects or stamp - hit[1] > self.p.track_memory_s:
            return None
        o = self.objects[hit[0]]
        return o.id if np.linalg.norm(o.position - det["position"]) <= self.p.track_max_jump_m else None

    def _match(self, det):
        """The stored object this detection is, or None. Candidates: within assoc_dist_m, with the same label (unless
        they look clearly different: cosine < other_look) or looking the same (cosine >= same_look). Best: the highest
        position_weight * closeness + (1 - position_weight) * look; look 0.5 (neutral) without embeddings."""
        e = _unit(det.get("embedding"))
        best, best_score = None, -math.inf
        for o in self.objects.values():
            d = float(np.linalg.norm(o.position - det["position"]))
            if d > self.p.assoc_dist_m:
                continue
            look = float(o.embedding @ e) if e is not None and o.embedding is not None else None
            same_label = det["label"] in o.labels
            if not (same_label and (look is None or look >= self.p.other_look)
                    or look is not None and look >= self.p.same_look):
                continue
            closeness = 1.0 - d / self.p.assoc_dist_m
            look_score = 0.5 if look is None else min(1.0, max(0.0, (look - 0.5) / 0.5))
            score = self.p.position_weight * closeness + (1.0 - self.p.position_weight) * look_score
            if score > best_score:
                best, best_score = o.id, score
        return best

    def prune(self, now):
        """Forget objects not seen for too long and stale track links (times are message stamps). Returns removed ids."""
        gone = []
        for oid, o in list(self.objects.items()):
            if o.observations < self.p.min_observations:
                ttl = self.p.unconfirmed_ttl_s
            else:
                moving = any(w in self.p.dynamic_classes for w in o.label.split())
                ttl = self.p.dynamic_ttl_s if moving else self.p.ttl_s
            if ttl > 0 and now - o.last_seen > ttl:
                del self.objects[oid]
                gone.append(oid)
        self.tracks = {k: v for k, v in self.tracks.items()
                       if v[0] in self.objects and now - v[1] <= self.p.track_memory_s}
        return gone

    def published(self):
        return [o for o in self.objects.values() if o.observations >= self.p.min_observations]

    def query(self, text, text_vec=None, k=5):
        """Published objects matching a text, best first: [(score, object)], at most k.
        By class: a label the object was ever detected as appears in the text ("chair", "the red chair").
        By appearance: the cosine similarity of the text's OpenCLIP embedding (text_vec, unit length) with the
        object's. Score = similarity + LABEL_BONUS when the class matches too; an object needs a class match, or a
        similarity >= MIN_SIMILARITY within NEAR_BEST of the best one (the detector's label can be wrong: CLIP still
        finds a suitcase labelled "chair"). A class match without an embedding to compare (no text_vec, or an object
        created from detections without one) scores as a borderline look, MIN_SIMILARITY + LABEL_BONUS; ties: most seen."""
        words = " %s " % " ".join(str(text).lower().split())
        tv = _unit(text_vec)
        rows = []
        for o in self.published():
            label = any(" %s " % l in words for l in o.labels)
            sim = float(o.embedding @ tv) if tv is not None and o.embedding is not None else None
            rows.append((o, label, sim))
        best = max([s for _, _, s in rows if s is not None], default=0.0)
        out = []
        for o, label, sim in rows:
            if sim is not None and (label or (sim >= MIN_SIMILARITY and sim >= best - NEAR_BEST)):
                out.append((sim + (LABEL_BONUS if label else 0.0), o))
            elif sim is None and label:
                out.append((MIN_SIMILARITY + LABEL_BONUS, o))
        return sorted(out, key=lambda so: (-so[0], -so[1].observations))[:k]

    def next_to_caption(self, now, retry_s=60.0):
        """The published object with an image and no caption to describe next (never asked first, then the one asked
        longest ago, at most every retry_s), marked as asked at now; or None."""
        todo = [o for o in self.published() if o.crop and o.caption is None
                and (o.caption_asked is None or now - o.caption_asked >= retry_s)]
        o = min(todo, key=lambda o: (o.caption_asked is not None, o.caption_asked or 0.0, o.id), default=None)
        if o is not None:
            o.caption_asked = now
        return o

    def set_caption(self, oid, text):
        """A captioner's answer (None: failed, asked again later)."""
        if oid in self.objects and text:
            self.objects[oid].caption = str(text).strip()

    def clear(self):
        self.objects.clear()
        self.tracks.clear()

    def to_dict(self, stamp, frame_id):
        objs = sorted(self.published(), key=lambda o: o.id)
        return {"stamp": stamp, "frame_id": frame_id, "map": self.map_name, "count": len(objs),
                "stored": len(self.objects), "objects": [o.to_dict() for o in objs]}
