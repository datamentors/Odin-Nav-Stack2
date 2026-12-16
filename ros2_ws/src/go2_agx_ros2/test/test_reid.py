"""Person Re-ID: which person in view is the target (pure logic; the model is a stand-in), and that it reaches the track."""
import base64
import time

import numpy as np
import pytest

from go2_agx_ros2.logic import reid as R
from go2_agx_ros2.logic.tracks import TrackBook

MODEL = "osnet_ain_x1_0_msmt17_256x128_v1"


def unit(i, noise=0.0, seed=0):
    v = np.zeros(512, np.float32)
    v[i] = 1.0
    v += np.random.default_rng(seed).normal(0, noise, 512).astype(np.float32)
    return v / np.linalg.norm(v)


def b64(v):
    return base64.b64encode(np.asarray(v, "<f4").tobytes()).decode()


def test_decide_wants_the_threshold_and_a_margin_over_the_next_person():
    assert R.decide([]) is None
    assert R.decide([0.50, 0.30]) is None                  # nobody is close enough
    assert R.decide([0.40, 0.80]) == 1
    assert R.decide([0.80, 0.78]) is None                  # two look alike: say nothing rather than pick one
    assert R.decide([0.70]) == 0                           # alone, only the threshold counts


def test_iou():
    assert R.iou((0, 0, 10, 10), (0, 0, 10, 10)) == 1.0
    assert R.iou((0, 0, 10, 10), (20, 20, 30, 30)) == 0.0
    assert 0.3 < R.iou((0, 0, 10, 10), (5, 0, 15, 10)) < 0.4


def test_the_target_is_parsed_and_a_gallery_of_another_model_is_refused():
    name, g = R.parse_target({"name": " Ana ", "model_id": MODEL, "gallery": [b64(unit(1) * 3), b64(unit(2))]}, MODEL)
    assert name == "Ana" and g.shape == (2, 512) and np.allclose(np.linalg.norm(g, axis=1), 1.0)
    with pytest.raises(ValueError, match="another|made by"):
        R.parse_target({"name": "Ana", "model_id": "other", "gallery": [b64(unit(1))]}, MODEL)
    with pytest.raises(ValueError, match="no appearance"):
        R.parse_target({"name": "Ana", "model_id": MODEL, "gallery": []}, MODEL)
    with pytest.raises(ValueError, match="512"):
        R.parse_target({"name": "Ana", "model_id": MODEL, "gallery": [b64(np.ones(10))]}, MODEL)
    with pytest.raises(ValueError, match="name"):
        R.parse_target({"model_id": MODEL, "gallery": [b64(unit(1))]}, MODEL)


class Frame:
    """A frame where each person's box is filled with a value that the fake model maps to a vector."""

    def __init__(self, people, w=640, h=480):
        self.img = np.zeros((h, w, 3), np.uint8)
        self.boxes = []
        for (x1, y1, x2, y2), val in people:
            self.img[y1:y2, x1:x2] = val
            self.boxes.append((x1, y1, x2, y2))


def fake_embed(crops):
    return np.stack([unit(int(c[c.shape[0] // 2, c.shape[1] // 2, 0]) % 50) for c in crops])


def wait(cond, t=2.0):
    end = time.time() + t
    while time.time() < end:
        if cond():
            return True
        time.sleep(0.01)
    return False


def worker(**kw):
    w = R.ReidWorker(fake_embed, period_s=0.0, **kw)
    w.set_target("Ana", np.stack([unit(7)]))   # Ana looks like value 7
    return w


def test_the_target_is_tagged_and_the_other_person_is_not():
    w = worker()
    f = Frame([((50, 50, 150, 300), 7), ((300, 50, 400, 300), 9)])
    w.submit(f.img, f.boxes)
    assert wait(lambda: w.tag(f.boxes[0]) is not None)
    assert w.tag(f.boxes[0])[0] == "Ana" and w.tag(f.boxes[0])[1] > 0.99
    name, score = w.tag(f.boxes[1])
    assert name == "" and score < 0.1
    assert w.tag((520, 50, 600, 300)) is None              # someone who was not looked at has no tag
    w.close()


def test_a_tag_follows_the_person_as_the_box_moves_and_expires():
    t = [100.0]
    w = R.ReidWorker(fake_embed, period_s=0.0, ttl_s=1.5, clock=lambda: t[0])
    w.set_target("Ana", np.stack([unit(7)]))
    f = Frame([((50, 50, 150, 300), 7)])
    w.submit(f.img, f.boxes)
    assert wait(lambda: w.tag(f.boxes[0]) is not None)
    assert w.tag((60, 50, 160, 300))[0] == "Ana"           # moved a little: same person
    assert w.tag((400, 50, 500, 300)) is None              # another place
    t[0] += 2.0
    assert w.tag(f.boxes[0]) is None                       # too old to say
    w.close()


def test_with_one_crop_at_a_time_the_people_nobody_looked_at_come_first():
    w = worker(max_crops=1)
    f = Frame([((50, 50, 250, 400), 7), ((300, 50, 360, 200), 9)])   # the first is the larger
    w.submit(f.img, f.boxes)
    assert wait(lambda: w.tag(f.boxes[0]) is not None)
    w.submit(f.img, f.boxes)                                # the large one has a tag: the small one is next
    assert wait(lambda: w.tag(f.boxes[1]) is not None)
    w.close()


def test_nothing_runs_without_a_target_and_a_new_target_forgets_the_old_tags():
    w = R.ReidWorker(fake_embed, period_s=0.0)
    f = Frame([((50, 50, 150, 300), 7)])
    w.submit(f.img, f.boxes)
    time.sleep(0.2)
    assert w.tag(f.boxes[0]) is None and not w.active
    w.set_target("Ana", np.stack([unit(7)]))
    w.submit(f.img, f.boxes)
    assert wait(lambda: w.tag(f.boxes[0]) is not None)
    w.clear()
    assert w.tag(f.boxes[0]) is None and not w.active
    w.close()


def test_people_too_small_to_tell_apart_are_skipped():
    w = worker()
    f = Frame([((50, 50, 60, 70), 7)])
    w.submit(f.img, f.boxes)
    time.sleep(0.2)
    assert w.tag(f.boxes[0]) is None
    w.close()


def test_a_failing_model_does_not_kill_the_worker():
    calls = []

    def flaky(crops):
        calls.append(1)
        if len(calls) == 1:
            raise RuntimeError("model blew up")
        return fake_embed(crops)

    w = R.ReidWorker(flaky, period_s=0.0)
    w.set_target("Ana", np.stack([unit(7)]))
    f = Frame([((50, 50, 150, 300), 7)])
    w.submit(f.img, f.boxes)
    assert wait(lambda: w.error)
    w.submit(f.img, f.boxes)
    assert wait(lambda: w.tag(f.boxes[0]) is not None)
    w.close()


def test_the_judgement_is_on_the_person_track_for_a_while_then_gone():
    b = TrackBook(min_hits=1)
    b.update([("person", 1.0, 1.0, 0.5, 0.9, 0.5, ("Ana", 0.81))], now=0.0)
    s = b.snapshot(0.0)[0]
    assert s["who"] == "Ana" and s["who_score"] == 0.81
    b.update([("person", 1.05, 1.0, 0.5, 0.9, 0.5, None)], now=2.0)       # seen again without a new judgement
    assert b.snapshot(2.0)[0]["who"] == "Ana"
    assert "who" not in b.snapshot(7.0)[0]                                  # judged too long ago
    b.update([("person", 1.0, 1.0, 0.5, 0.9, 0.5, ("", 0.31))], now=7.5)    # judged: not the one
    assert b.snapshot(7.5)[0]["who"] == "" and b.snapshot(7.5)[0]["who_score"] == 0.31
    b.update([("chair", 4.0, 1.0, 0.5, 0.9)], now=8.0)                      # objects without a judgement have no keys
    assert all("who" not in o for o in b.snapshot(8.0) if o["name"] == "chair")
