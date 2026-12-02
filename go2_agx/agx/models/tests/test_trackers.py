"""The dependency-free IoU tracker: IDs stay with moving objects, per class."""
import numpy as np

from models.trackers import make_tracker


def step(trk, rows):
    b, s, c = (np.array(v) for v in zip(*rows))
    ids, extra = trk.update(None, b.astype(np.float32), s.astype(np.float32), c.astype(np.int64))
    return list(ids)


def test_ids_follow_moving_objects():
    trk = make_tracker("iou")
    a = step(trk, [((0, 0, 100, 100), 0.9, 0), ((300, 0, 400, 100), 0.9, 56)])
    b = step(trk, [((10, 5, 110, 105), 0.9, 0), ((305, 0, 405, 100), 0.9, 56)])
    assert a == b and len(set(a)) == 2


def test_another_class_in_the_same_place_is_another_track():
    trk = make_tracker("iou")
    a = step(trk, [((0, 0, 100, 100), 0.9, 0)])
    b = step(trk, [((0, 0, 100, 100), 0.9, 56)])
    assert a != b


def test_unknown_tracker_is_an_error():
    try:
        make_tracker("nope")
    except ValueError:
        return
    raise AssertionError("expected ValueError")
