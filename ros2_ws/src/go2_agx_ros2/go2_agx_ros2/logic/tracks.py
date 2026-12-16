"""Object tracks and the semantic map: pure logic, no ROS.

Detections (class name + a point in the map frame) are associated with existing tracks of the same class
by distance, greedily nearest-first, inside a per-class gate. A track is *tentative* until it has been seen
`min_hits` times (one-frame false positives never reach the map), then *confirmed*. Confirmed tracks stay in
the map after the object leaves the view (`visible` = False) for `ttl_s`; dynamic classes (people, animals)
are dropped sooner, since where they were says nothing about where they are.
"""
import math

DYNAMIC = frozenset({"person", "cat", "dog"})
WHO_TTL_S = 6.0   # a person's appearance match (`who`) is reported for this long after it was last judged


def transform_point(t, q, x, y, z):
    """Point (x, y, z) of a child frame in the parent frame: rotate by the unit quaternion q = (qx, qy, qz, qw), then
    add the translation t. (geometry.point_to_map_xy returns only x, y; the semantic map also keeps the height.)"""
    qx, qy, qz, qw = q
    # v' = v + 2*qw*(u x v) + 2*(u x (u x v)), u = (qx, qy, qz)
    cx, cy, cz = qy * z - qz * y, qz * x - qx * z, qx * y - qy * x
    dx, dy, dz = qy * cz - qz * cy, qz * cx - qx * cz, qx * cy - qy * cx
    return (t[0] + x + 2.0 * (qw * cx + dx), t[1] + y + 2.0 * (qw * cy + dy), t[2] + z + 2.0 * (qw * cz + dz))


class Track:
    __slots__ = ("id", "name", "x", "y", "z", "conf", "hits", "first_seen", "last_seen", "sources", "size",
                 "who", "who_score", "who_at")

    def __init__(self, tid, name, x, y, z, conf, now, source, size=0.3):
        self.id, self.name = tid, name
        self.x, self.y, self.z = x, y, z
        self.conf, self.hits = conf, 1
        self.first_seen = self.last_seen = now
        self.sources = {source}
        self.size = size
        self.who, self.who_score, self.who_at = "", None, 0.0   # appearance match (person Re-ID), when one is asked for

    def dist(self, x, y):
        return math.hypot(self.x - x, self.y - y)

    def as_dict(self, now, visible_s):
        d = self._as_dict(now, visible_s)
        if self.who_score is not None and now - self.who_at <= WHO_TTL_S:
            d["who"], d["who_score"] = self.who, round(self.who_score, 2)
        return d

    def _as_dict(self, now, visible_s):
        return {"id": self.id, "name": self.name, "x": round(self.x, 3), "y": round(self.y, 3), "z": round(self.z, 3),
                "conf": round(self.conf, 2), "hits": self.hits, "size": round(self.size, 2),
                "age_s": round(now - self.first_seen, 1), "unseen_s": round(now - self.last_seen, 1),
                "visible": now - self.last_seen <= visible_s, "sources": sorted(self.sources)}


class TrackBook:
    def __init__(self, gate_m=0.8, dynamic_gate_m=1.5, min_hits=3, alpha=0.3, dynamic_alpha=0.6, visible_s=2.0,
                 tentative_ttl_s=2.0, dynamic_ttl_s=8.0, ttl_s=900.0, min_conf=0.0):
        self.gate_m, self.dynamic_gate_m, self.min_hits = gate_m, dynamic_gate_m, min_hits
        self.alpha, self.dynamic_alpha, self.visible_s = alpha, dynamic_alpha, visible_s
        self.tentative_ttl_s, self.dynamic_ttl_s, self.ttl_s = tentative_ttl_s, dynamic_ttl_s, ttl_s
        self.min_conf = min_conf
        self.tracks = []
        self._next = 1

    def _gate(self, name):
        return self.dynamic_gate_m if name in DYNAMIC else self.gate_m

    def update(self, dets, now, source="yolo", weight=1):
        """dets: [(name, x, y, z, conf)] in the map frame (size optional as a 6th item, and a 7th: the person Re-ID
        judgement (who, score), who being "" for a person who is not the one asked for). Returns the tracks touched.
        weight: hits one detection counts for (a deliberate one-shot query, e.g. Florence-2, passes min_hits: it confirms at once)."""
        pairs = []
        for di, d in enumerate(dets):
            name, x, y = d[0], d[1], d[2]
            if d[4] < self.min_conf:
                continue
            for t in self.tracks:
                if t.name == name:
                    dist = t.dist(x, y)
                    if dist <= self._gate(name):
                        pairs.append((dist, di, t))
        pairs.sort(key=lambda p: p[0])
        used_d, used_t, touched = set(), set(), []
        for _dist, di, t in pairs:
            if di in used_d or id(t) in used_t:
                continue
            used_d.add(di)
            used_t.add(id(t))
            self._merge(t, dets[di], now, source, weight)
            self._tag(t, dets[di], now)
            touched.append(t)
        for di, d in enumerate(dets):
            if di in used_d or d[4] < self.min_conf:
                continue
            t = Track(self._next, d[0], d[1], d[2], d[3], d[4], now, source, d[5] if len(d) > 5 else 0.3)
            t.hits = weight
            self._tag(t, d, now)
            self._next += 1
            self.tracks.append(t)
            touched.append(t)
        return touched

    @staticmethod
    def _tag(t, d, now):
        if len(d) > 6 and d[6]:
            t.who, t.who_score, t.who_at = str(d[6][0]), float(d[6][1]), now

    def _merge(self, t, d, now, source, weight=1):
        a = self.dynamic_alpha if t.name in DYNAMIC else self.alpha
        t.x += a * (d[1] - t.x)
        t.y += a * (d[2] - t.y)
        t.z += a * (d[3] - t.z)
        t.conf = max(t.conf * 0.9, d[4])
        if len(d) > 5:
            t.size += a * (d[5] - t.size)
        t.hits += weight
        t.last_seen = now
        t.sources.add(source)

    def prune(self, now):
        """Drops what has expired; returns the ids that left the map."""
        keep, gone = [], []
        for t in self.tracks:
            unseen = now - t.last_seen
            if t.hits < self.min_hits:
                limit = self.tentative_ttl_s
            elif t.name in DYNAMIC:
                limit = self.dynamic_ttl_s
            else:
                limit = self.ttl_s
            (gone if unseen > limit else keep).append(t)
        self.tracks = keep
        return [t.id for t in gone]

    def confirmed(self):
        return [t for t in self.tracks if t.hits >= self.min_hits]

    def snapshot(self, now):
        return [t.as_dict(now, self.visible_s) for t in self.confirmed()]
