"""The detector node's per-frame work: service objects -> full-resolution boxes in 3D, masks, the overlay; follow N."""
import base64
import math

import cv2
import numpy as np

from perception_core import perception as P

K = {"fx": 700.0, "fy": 700.0, "cx": 800.0, "cy": 648.0, "skew": 0.0}


def obj(box, name="chair", target=False, tid=None, mask_index=None, source="detector"):
    return {"name": name, "cls": 56, "score": 0.8, "box": box, "track_id": tid, "target": target, "source": source,
            "mask_index": mask_index}


def test_auto_scale_sends_the_detector_input_size():
    assert abs(P.model_scale(1600, 1296, 640) - 0.4) < 1e-9
    assert P.model_scale(1600, 1296, 640, scale_percent=30) == 0.3
    assert P.model_scale(320, 240, 640) == 1.0   # never upscaled


def test_objects_come_back_at_full_resolution_with_the_near_surface_depth():
    depth = np.full((1296, 1600), 6.0, np.float32)
    depth[400:900:2, 600:1000:2] = 2.0           # sparse lidar points on the chair, the wall behind
    (o,) = P.place([obj([240, 160, 400, 360])], 0.4, depth, K)
    assert o["box"] == [600.0, 400.0, 1000.0, 900.0]
    assert abs(o["xyz"][2] - 2.0) < 0.05 and o["size"][0] > 0


def test_no_depth_no_3d_and_ignored_classes_dropped_unless_target():
    objs = [obj([0, 0, 10, 10], "airplane"), obj([0, 0, 10, 10], "airplane", target=True, tid=1), obj([0, 0, 10, 10])]
    out = P.place(objs, 1.0, None, K, ignore={"airplane"})
    assert [(o["name"], o["target"]) for o in out] == [("airplane", True), ("chair", False)]
    assert all(o["xyz"] is None for o in out)


def test_mask_label_is_full_size_and_keeps_only_kept_objects():
    small = np.zeros((52, 64), np.uint8)
    small[10:20, 10:20], small[30:40, 30:40] = 1, 2
    png = base64.b64encode(cv2.imencode(".png", small)[1].tobytes()).decode()
    label = P.mask_label(png, [obj([0, 0, 1, 1], mask_index=2)], 640, 520)
    assert label.shape == (520, 640) and set(np.unique(label)) == {0, 2}
    assert P.mask_label(None, [], 640, 520) is None


def test_debug_overlay_marks_the_target_and_tints_masks():
    img = np.full((1296, 1600, 3), 100, np.uint8)
    label = np.zeros((1296, 1600), np.uint8)
    label[100:300, 100:300] = 1
    objs = [dict(obj([100, 100, 300, 300], target=True, tid=4, mask_index=1), xyz=[0, 0, 2.0], size=[0.3, 0.3])]
    vis = P.draw_debug(img, objs, label, "test")
    assert vis.shape == img.shape and not np.array_equal(vis[200, 200], img[200, 200])
    assert (vis[:, :, 2] == 255).any() and (img == 100).all()   # red target drawn, input untouched
    assert P.draw_debug(img, objs, label, "test", width=800).shape == (648, 800, 3)


def test_follow_n_selects_the_same_object_in_the_detector_output():
    doc = {"stamp": 12.5, "objects": [dict(obj([0, 0, 10, 10], "person"), xyz=[0.0, 0.0, 2.0]),
                                      dict(obj([50, 0, 90, 40], "person"), xyz=[1.0, 0.0, 3.0]),
                                      dict(obj([0, 0, 10, 10], "chair"), xyz=[1.0, 0.0, 3.0])]}
    near = lambda p: (lambda xyz: math.dist(xyz, p))
    assert P.select_request(doc, "person", near((0.95, 0.0, 3.05))) == {"box": [50, 0, 90, 40], "stamp": 12.5, "name": "person"}
    assert P.select_request(doc, "person", near((3.0, 0.0, 6.0))) is None   # nobody there
    assert P.select_request(doc, "dog", near((1.0, 0.0, 3.0))) is None
    assert P.select_request(None, "person", near((1.0, 0.0, 3.0))) is None  # GPU detector not running


def test_tracked_is_the_target_with_a_3d_point():
    doc = {"objects": [dict(obj([0, 0, 1, 1]), xyz=[0.0, 0.0, 1.0]), dict(obj([0, 0, 1, 1], target=True, tid=4), xyz=None)]}
    assert P.tracked(doc) is None   # target without depth
    doc["objects"][1]["xyz"] = [0.5, 0.0, 2.0]
    assert P.tracked(doc)["track_id"] == 4
    assert P.tracked(None) is None


def test_embeddings_arrive_as_base64_float16():
    v = np.array([0.6, 0.8], np.float16)
    assert np.allclose(P.unpack(base64.b64encode(v.tobytes()).decode()), [0.6, 0.8], atol=1e-3)
    assert P.unpack(None) is None


def test_the_crop_has_a_border_and_a_bounded_size():
    img = np.zeros((1296, 1600, 3), np.uint8)
    img[400:900, 600:1000] = 255                                     # the object, 400 x 500 px
    jpg, mask, sharpness = P.object_image(img, [600, 400, 1000, 900])
    assert sharpness > 60                                            # a hard white edge on black
    assert mask is None                                              # no mask from the model
    crop = cv2.imdecode(np.frombuffer(base64.b64decode(jpg), np.uint8), cv2.IMREAD_COLOR)
    assert max(crop.shape[:2]) == 256 and abs(crop.shape[1] / crop.shape[0] - 480 / 600) < 0.02   # 10 % border each side
    assert crop[0, 0].max() < 40 and crop[crop.shape[0] // 2, crop.shape[1] // 2].min() > 200


def test_the_mask_comes_back_at_the_size_of_the_crop():
    img = np.zeros((1296, 1600, 3), np.uint8)
    small = np.zeros((60, 48), np.uint8)
    small[10:50, 8:40] = 255                                         # the service's mask over the box + border
    png = base64.b64encode(cv2.imencode(".png", small)[1].tobytes()).decode()
    jpg, mask, _ = P.object_image(img, [600, 400, 1000, 900], png)
    dec = lambda b, f: cv2.imdecode(np.frombuffer(base64.b64decode(b), np.uint8), f)
    m, c = dec(mask, cv2.IMREAD_GRAYSCALE), dec(jpg, cv2.IMREAD_COLOR)
    assert m.shape == c.shape[:2] and m[m.shape[0] // 2, m.shape[1] // 2] == 255 and m[0, 0] == 0
