"""Tracks and the semantic map: association, confirmation, expiry (pure logic)."""
from go2_agx_ros2.logic.tracks import TrackBook


def det(name, x, y, conf=0.9, z=0.5):
    return (name, x, y, z, conf)


def test_same_object_seen_again_is_one_track_and_is_confirmed_after_min_hits():
    b = TrackBook(min_hits=3)
    for i in range(3):
        b.update([det("chair", 2.0 + 0.02 * i, 1.0)], now=float(i))
    assert len(b.tracks) == 1 and b.tracks[0].hits == 3
    assert [t.name for t in b.confirmed()] == ["chair"]
    assert abs(b.tracks[0].x - 2.0) < 0.05


def test_a_one_frame_false_positive_never_reaches_the_map_and_expires():
    b = TrackBook(min_hits=3, tentative_ttl_s=2.0)
    b.update([det("vase", 5.0, 5.0)], now=0.0)
    assert b.confirmed() == [] and b.snapshot(0.0) == []
    assert b.prune(1.0) == [] and b.prune(2.5) == [1]
    assert b.tracks == []


def test_two_objects_of_one_class_stay_two_tracks_and_ids_never_swap():
    b = TrackBook(min_hits=1)
    b.update([det("chair", 0.0, 0.0), det("chair", 3.0, 0.0)], now=0.0)
    ids = {t.id: (t.x, t.y) for t in b.tracks}
    b.update([det("chair", 3.05, 0.0), det("chair", 0.05, 0.0)], now=1.0)   # order flipped
    assert len(b.tracks) == 2
    for t in b.tracks:
        assert abs(t.x - ids[t.id][0]) < 0.2


def test_different_classes_never_merge_and_far_detections_start_new_tracks():
    b = TrackBook(min_hits=1, gate_m=0.8)
    b.update([det("chair", 1.0, 1.0), det("table", 1.0, 1.0)], now=0.0)
    assert len(b.tracks) == 2
    b.update([det("chair", 1.0, 2.5)], now=1.0)                             # 1.5 m away: another chair
    assert len([t for t in b.tracks if t.name == "chair"]) == 2


def test_confirmed_static_objects_persist_out_of_view_but_people_expire():
    b = TrackBook(min_hits=2, visible_s=2.0, dynamic_ttl_s=8.0, ttl_s=900.0)
    for i in range(2):
        b.update([det("chair", 2.0, 0.0), det("person", 4.0, 0.0)], now=float(i))
    snap = {o["name"]: o for o in b.snapshot(2.0)}
    assert snap["chair"]["visible"] and snap["person"]["visible"]
    snap = {o["name"]: o for o in b.snapshot(30.0)}
    assert not snap["chair"]["visible"] and snap["chair"]["unseen_s"] > 20
    assert b.prune(30.0) != [] and [t.name for t in b.tracks] == ["chair"]   # the person is gone, the chair remains


def test_sources_are_recorded_and_low_confidence_is_ignored():
    b = TrackBook(min_hits=1, min_conf=0.3)
    b.update([det("chair", 1.0, 1.0, conf=0.9)], now=0.0, source="yolo")
    b.update([det("chair", 1.05, 1.0, conf=0.8)], now=1.0, source="florence")
    b.update([det("cup", 0.0, 0.0, conf=0.1)], now=1.0)
    assert len(b.tracks) == 1 and b.tracks[0].sources == {"yolo", "florence"}


def test_transform_point_matches_the_xy_helper_and_keeps_the_height():
    import math

    from go2_agx_ros2.logic import geometry as G
    from go2_agx_ros2.logic.tracks import transform_point
    qz, qw = G.yaw_to_quat_zw(math.pi / 2)
    x, y, z = transform_point((10, 20, 1.0), (0, 0, qz, qw), 1.0, 0.0, 0.4)
    assert abs(x - 10) < 1e-9 and abs(y - 21) < 1e-9 and abs(z - 1.4) < 1e-9
    assert transform_point((0, 0, 0), (0, 0, 0, 1), 3, 4, 5) == (3, 4, 5)
    # a 90 degree roll about x sends the optical forward axis (z) onto -y
    r = math.sqrt(0.5)
    x, y, z = transform_point((0, 0, 0), (r, 0, 0, r), 0.0, 0.0, 2.0)
    assert abs(x) < 1e-9 and abs(y + 2.0) < 1e-9 and abs(z) < 1e-9


def test_a_weighted_one_shot_detection_confirms_at_once_and_merges_with_the_yolo_track():
    b = TrackBook(min_hits=3)
    b.update([det("chair", 2.0, 1.0)], now=0.0, source="yolo")             # tentative
    b.update([det("chair", 2.1, 1.0, conf=0.8)], now=1.0, source="florence", weight=3)
    assert len(b.tracks) == 1 and b.tracks[0].sources == {"yolo", "florence"}
    assert len(b.confirmed()) == 1
    b.update([det("table", 6.0, 1.0, conf=0.8)], now=1.0, source="florence", weight=3)
    assert [t.name for t in b.confirmed()] == ["chair", "table"]
