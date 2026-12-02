"""The detector service's behaviour: detections, target selection, following a class, the older /infer answer."""
import numpy as np

IMG = np.zeros((518, 640, 3), np.uint8)
CHAIR, PERSON = (100, 100, 200, 300), (400, 120, 460, 300)


def run(p, frames, conf=0.25, **kw):
    p.fake.frames = list(frames)
    return [p.detect(IMG, conf, stamp=i * 0.1, **kw) for i in range(len(frames))]


def test_detections_have_names_and_track_ids(pipeline):
    res = run(pipeline, [[(CHAIR, 0.9, 56), (PERSON, 0.8, 0)]] * 2)[-1]
    assert sorted(o["name"] for o in res["objects"]) == ["chair", "person"]
    assert all(o["track_id"] is not None for o in res["objects"]) and res["target"] is None


def test_weak_detections_are_not_reported(pipeline):
    res = run(pipeline, [[(CHAIR, 0.15, 56)]])[-1]
    assert res["objects"] == []


def test_a_box_picks_the_overlapping_track(pipeline):
    run(pipeline, [[(CHAIR, 0.9, 56), (PERSON, 0.8, 0)]] * 2)
    r = pipeline.select({"box": [395, 110, 465, 305], "stamp": 0.1})
    assert r["ok"]
    res = run(pipeline, [[(CHAIR, 0.9, 56), (PERSON, 0.8, 0)]])[-1]
    target = [o for o in res["objects"] if o["target"]]
    assert [o["name"] for o in target] == ["person"] and res["target"]["visible"]


def test_following_a_class_reacquires_after_a_loss(pipeline):
    r = pipeline.select({"name": "suitcase"})       # nothing seen yet: follows the next suitcase
    assert r["ok"] and r["target"] is None
    res = run(pipeline, [[(CHAIR, 0.9, 56)], [(CHAIR, 0.9, 56), (PERSON, 0.3, 28)]])[-1]
    assert res["target"] and res["target"]["visible"]
    first = res["target"]["id"]
    gone = [[(CHAIR, 0.9, 56)]] * 6                  # the suitcase leaves the view, then comes back elsewhere
    back = [[(CHAIR, 0.9, 56), ((10, 10, 60, 120), 0.4, 28)]] * 2
    res = run(pipeline, gone + back)[-1]
    assert res["target"]["visible"] and res["target"]["id"] != first
    assert [o["name"] for o in res["objects"] if o["target"]] == ["suitcase"]


def test_the_followed_class_is_reported_below_the_threshold(pipeline):
    pipeline.select({"name": "suitcase"})
    res = run(pipeline, [[(PERSON, 0.15, 28)]] * 2)[-1]   # 0.15 < conf 0.25 but >= FOCUS_CONF
    assert [o["name"] for o in res["objects"]] == ["suitcase"]


def test_clear_stops_following(pipeline):
    pipeline.select({"name": "suitcase"})
    assert pipeline.select({"clear": True})["ok"]
    res = run(pipeline, [[(PERSON, 0.6, 28)]] * 3)[-1]
    assert res["target"] is None


def test_without_a_tracker_selection_is_refused(make_pipeline):
    assert not make_pipeline("none").select({"name": "person"})["ok"]


def test_infer_answers_the_older_format(pipeline):
    pipeline.fake.frames = [[(CHAIR, 0.9, 56), (PERSON, 0.1, 0)]]
    rows = pipeline.infer(IMG, 0.25)
    assert rows == [[100.0, 100.0, 200.0, 300.0, 0.9, 56]]


def test_no_detector_reports_nothing_and_follows_no_class(make_pipeline):
    p = make_pipeline("none", detector="none")
    res = p.detect(IMG, 0.25)
    assert res["objects"] == [] and res["target"] is None and p.info()["names"] == {}


def test_an_object_gets_its_appearance_embedding_once_per_track_matching_text(pipeline):
    import base64
    vec = lambda b64: np.frombuffer(base64.b64decode(b64), np.float16)
    first, second = run(pipeline, [[(CHAIR, 0.9, 56), (PERSON, 0.8, 0)]] * 2, embed=True)
    by = {o["name"]: vec(o["embedding"]) for o in first["objects"]}
    text = vec(pipeline.embed_text({"text": "ab"})["embedding"])   # the fake: a 2-letter text = a 100 px wide box
    assert by["chair"] @ text > 0.99 and by["person"] @ text < 0.01
    assert all("embedding" not in o for o in second["objects"])                   # same tracks: not again
    assert all("embedding" not in o for o in run(pipeline, [[(CHAIR, 0.9, 56)]])[-1]["objects"])   # only when asked


def test_detections_without_a_track_get_no_embedding(make_pipeline):
    p = make_pipeline("none")
    assert all("embedding" not in o for o in run(p, [[(CHAIR, 0.9, 56)]], embed=True)[-1]["objects"])


def test_a_new_object_with_a_mask_gets_the_mask_over_its_box(pipeline):
    import base64
    import cv2
    m = np.zeros(IMG.shape[:2], bool)
    m[150:250, 120:180] = True                                       # inside the chair's box
    pipeline.fake.frames = [[(CHAIR, 0.9, 56), (PERSON, 0.8, 0)]]
    pipeline.fake.masks = [m, None]
    objs = {o["name"]: o for o in pipeline.detect(IMG, 0.25, stamp=0.0, embed=True)["objects"]}
    assert "mask_crop" not in objs["person"]                         # no mask from the model
    crop = cv2.imdecode(np.frombuffer(base64.b64decode(objs["chair"]["mask_crop"]), np.uint8), cv2.IMREAD_GRAYSCALE)
    assert crop.shape == (240, 120) and crop[100, 60] == 255 and crop[5, 5] == 0   # box 100 x 200 + 10 % each side


def test_captioners_none_and_unknown():
    import pytest
    from models.captioners import make_captioner
    assert make_captioner("none").caption(b"jpeg") is None
    with pytest.raises(ValueError):
        make_captioner("gpt")


def test_the_service_reports_its_captioner(make_pipeline):
    assert make_pipeline("iou").info()["captioner"] == "none"   # the default
