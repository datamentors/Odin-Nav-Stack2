import numpy as np
import pytest


class FakeDetector:
    """Scripted stand-in for a GPU detector: detect() returns the next frame's boxes from `frames`."""
    names = {0: "person", 28: "suitcase", 56: "chair"}
    input_size = 640
    desc = "fake"
    open_vocab = False

    def __init__(self):
        self.frames = []   # each: [(box, score, cls), ...]
        self.masks = None  # the next frame's masks (one per box, bool image or None), like YOLOE

    def detect(self, img, conf):
        frame = self.frames.pop(0) if self.frames else []
        masks, self.masks = self.masks or [None] * len(frame), None
        keep = [k for k, r in enumerate(frame) if r[1] >= conf]
        if not keep:
            return np.zeros((0, 4), np.float32), np.zeros(0, np.float32), np.zeros(0, np.int64), None
        b, s, c = zip(*[frame[k] for k in keep])
        m = [masks[k] for k in keep]
        return np.array(b, np.float32), np.array(s, np.float32), np.array(c, np.int64), m if any(x is not None for x in m) else None


class FakeEmbedder:
    """Stand-in for OpenCLIP: an object's embedding is one-hot on its box width / 10, a text's on its length."""
    dim = 8

    def images(self, img, boxes):
        return np.eye(self.dim, dtype=np.float32)[[int(b[2] - b[0]) // 10 % self.dim for b in boxes]]

    def text(self, text):
        return np.eye(self.dim, dtype=np.float32)[len(text) % self.dim]


@pytest.fixture
def make_pipeline(monkeypatch):
    """make_pipeline(tracker, detector="fake") -> a detector service Pipeline without GPU models: the fake detector
    (.fake, its frames) or the real "none", and the fake embedder."""
    from services import detector_service

    def make(tracker, detector="fake"):
        fake = FakeDetector()
        if detector == "fake":
            monkeypatch.setattr(detector_service, "make_detector", lambda *a, **k: fake)
        monkeypatch.setattr(detector_service, "Embedder", FakeEmbedder)
        p = detector_service.Pipeline(detector, tracker)
        p.fake = fake
        return p
    return make


@pytest.fixture
def pipeline(make_pipeline):
    """A Pipeline with the fake detector and the IoU tracker."""
    return make_pipeline("iou")
