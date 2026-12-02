"""The semantic map's object store, seen through what it publishes (to_dict)."""
import numpy as np

from perception_core.object_store import ObjectStore, Params


def det(label, x, y, score=0.8, track=None, source="yolov5"):
    return {"label": label, "score": score, "position": [x, y, 0.5], "source": source, "track_id": track,
            "size": [0.5, 0.9]}


def published(store, now=0.0):
    store.prune(now)
    return store.to_dict(now, "map")


def test_repeated_sightings_become_one_published_object():
    s = ObjectStore(Params(min_observations=3))
    for k in range(5):   # the same chair, 5 noisy sightings
        s.ingest(det("Chair", 2.0 + 0.05 * (-1) ** k, 1.0), 10.0 + k)
    d = published(s, 15.0)
    assert d["count"] == 1
    o = d["objects"][0]
    assert o["label"] == "chair" and o["observations"] == 5 and abs(o["position"][0] - 2.0) < 0.06


def test_too_few_sightings_are_not_published_and_are_forgotten():
    s = ObjectStore(Params(min_observations=3, unconfirmed_ttl_s=10.0))
    s.ingest(det("chair", 0, 0), 1.0)
    s.ingest(det("chair", 0, 0), 2.0)
    assert published(s, 2.0)["count"] == 0 and published(s, 2.0)["stored"] == 1
    assert published(s, 20.0)["stored"] == 0


def test_objects_apart_or_of_other_labels_stay_separate():
    s = ObjectStore(Params(min_observations=1))
    s.ingest(det("chair", 0, 0), 1)
    s.ingest(det("chair", 3.0, 0), 2)     # 3 m away
    s.ingest(det("table", 0.1, 0), 3)     # other label at the same place
    assert sorted(o["label"] for o in published(s)["objects"]) == ["chair", "chair", "table"]


def test_tracker_id_keeps_one_object_and_label_follows_the_votes():
    s = ObjectStore(Params(min_observations=1))
    s.ingest(det("couch", 0, 0, score=0.5, track=7), 1.0)
    for k in range(3):   # the tracker keeps its ID while the detector changes its mind
        s.ingest(det("chair", 0.2, 0, score=0.9, track=7), 1.5 + k * 0.5)
    d = published(s, 3.0)
    assert d["count"] == 1 and d["objects"][0]["label"] == "chair"


def test_a_tracker_id_does_not_drag_an_object_across_the_room():
    s = ObjectStore(Params(min_observations=1))
    s.ingest(det("chair", 0, 0, track=1), 1.0)
    s.ingest(det("chair", 5.0, 0, track=1), 1.1)   # same ID, 5 m jump: another object
    assert published(s, 1.1)["count"] == 2


def test_people_expire_furniture_stays():
    s = ObjectStore(Params(min_observations=1, dynamic_ttl_s=10.0))
    s.ingest(det("person", 0, 0), 0.0)
    s.ingest(det("chair", 2, 0), 0.0)
    assert [o["label"] for o in published(s, 30.0)["objects"]] == ["chair"]


def test_clear_empties_the_map():
    s = ObjectStore(Params(min_observations=1))
    s.ingest(det("chair", 0, 0), 0.0)
    s.clear()
    assert published(s)["stored"] == 0


def vec(*v):
    return np.array(v, np.float32)


def test_query_by_class_and_by_appearance():
    s = ObjectStore(Params(min_observations=1))
    s.ingest(dict(det("chair", 0, 0), embedding=vec(1, 0, 0)), 1.0)
    s.ingest(dict(det("chair", 5, 0), embedding=vec(0, 1, 0)), 1.0)
    s.ingest(dict(det("chair", 9, 0), embedding=vec(0.3, 0.1, 0.95)), 1.0)   # a suitcase the detector called "chair"
    s.ingest(dict(det("bed", 3, 3), embedding=vec(0.6, 0.6, 0.53)), 1.0)       # looks vaguely like it
    assert {o.label for _, o in s.query("the chair")} == {"chair"}            # by class, no text embedding
    best = [o for _, o in s.query("a red chair", vec(0, 1, 0))]
    assert best[0].position[0] == 5                                           # the chair that looks like it first
    found = [o.position[0] for _, o in s.query("a suitcase", vec(0.3, 0.1, 0.95))]
    assert found == [9]                                  # by look despite its label; the vague look-alike is left out
    assert s.query("a lamp", vec(0, -1, 0)) == []                             # neither class nor look


def test_the_appearance_follows_new_sightings():
    s = ObjectStore(Params(min_observations=1))
    oid, _ = s.ingest(dict(det("chair", 0, 0), embedding=vec(1, 0, 0)), 1.0)
    for t in range(2, 12):   # seen from another side: still close enough to be the same object (cosine 0.8)
        assert s.ingest(dict(det("chair", 0, 0), embedding=vec(0.8, 0.6, 0)), float(t))[0] == oid
    e = s.objects[oid].embedding
    assert abs(float(np.linalg.norm(e)) - 1.0) < 1e-5 and e[1] > 0.4


def test_merging_by_appearance_with_position_first():
    look = lambda c: vec(c, float(np.sqrt(1 - c * c)), 0)   # cosine c with vec(1, 0, 0)
    s = ObjectStore(Params(min_observations=1))
    chair, _ = s.ingest(dict(det("chair", 0, 0), embedding=vec(1, 0, 0)), 1.0)
    assert s.ingest(dict(det("couch", 0.2, 0), embedding=look(0.9)), 2.0) == (chair, False)   # label flip, same look
    assert s.ingest(dict(det("bench", 0.2, 0), embedding=look(0.7)), 3.0)[1]                  # other label, other look
    assert s.ingest(dict(det("chair", 0.3, 0), embedding=vec(0.4, 0, 0.92)), 4.0)[1]          # same label, clearly not it
    assert s.ingest(dict(det("chair", 2.0, 0), embedding=vec(1, 0, 0)), 5.0)[1]               # same look, too far


def test_position_decides_between_two_similar_objects():
    s = ObjectStore(Params(min_observations=1))
    near, _ = s.ingest(dict(det("chair", 0, 0), embedding=vec(0.8, 0.6, 0)), 1.0)
    far, _ = s.ingest(dict(det("chair", 0.55, 0), embedding=vec(1, 0, 0)), 1.0)
    assert s.ingest(dict(det("chair", 0.05, 0), embedding=vec(1, 0, 0)), 2.0)[0] == near   # closer beats a better look


def test_prompt_labels_of_people_are_forgotten_like_people():
    s = ObjectStore(Params(min_observations=1))
    s.ingest(det("person sitting", 0, 0), 1.0)
    s.ingest(det("chair", 3, 0), 1.0)
    s.prune(1.0 + 11.0)
    assert [o.label for o in s.published()] == ["chair"]


def test_a_class_match_without_an_embedding_does_not_outrank_a_good_look():
    s = ObjectStore(Params(min_observations=1))
    for t in range(6):
        s.ingest(det("chair", 0, 0), float(t))                          # often seen, never with an embedding
    s.ingest(dict(det("chair", 5, 0), embedding=vec(1, 0, 0)), 1.0)     # looks just like the text
    assert [o.position[0] for _, o in s.query("the chair", vec(1, 0, 0))] == [5, 0]


def test_an_object_keeps_its_first_image_and_mask():
    s = ObjectStore(Params(min_observations=1))
    oid, _ = s.ingest(det("chair", 0, 0), 1.0)                       # no image yet
    s.ingest(dict(det("chair", 0, 0), crop="first", mask="first mask"), 2.0)
    s.ingest(dict(det("chair", 0, 0), crop="second", mask="second mask"), 3.0)
    assert (s.objects[oid].crop, s.objects[oid].mask) == ("first", "first mask")


def test_objects_record_the_map_they_were_seen_on():
    s = ObjectStore(Params(min_observations=1))
    s.map_name = "restaurant"
    s.ingest(det("chair", 1, 1), 1.0)
    doc = s.to_dict(1.0, "map")
    assert doc["map"] == "restaurant" and doc["objects"][0]["map"] == "restaurant"


def test_an_object_is_published_after_five_sightings_by_default():
    s = ObjectStore()
    for t in range(4):
        s.ingest(det("chair", 0, 0), float(t))
    assert s.published() == []
    s.ingest(det("chair", 0, 0), 4.0)
    assert [o.label for o in s.published()] == ["chair"]


def test_each_published_object_with_an_image_is_captioned_once():
    s = ObjectStore(Params(min_observations=1))
    a, _ = s.ingest(dict(det("chair", 0, 0), crop="img a"), 1.0)
    b, _ = s.ingest(dict(det("bed", 5, 0), crop="img b"), 1.0)
    s.ingest(det("lamp", 9, 0), 1.0)                                  # no image: nothing to describe
    first = s.next_to_caption(100.0)
    second = s.next_to_caption(100.0)
    assert {first.id, second.id} == {a, b} and s.next_to_caption(100.0) is None   # one request each
    s.set_caption(first.id, " A grey office chair. ")
    s.set_caption(second.id, None)                                    # the captioner failed
    assert s.next_to_caption(130.0) is None                           # retried only after a minute
    assert s.next_to_caption(161.0).id == second.id
    assert s.to_dict(1.0, "map")["objects"][0]["caption"] in ("A grey office chair.", None)
    assert s.objects[first.id].caption == "A grey office chair."


def test_a_blurry_image_is_replaced_by_a_sharper_one_and_described_again():
    s = ObjectStore(Params(min_observations=1))
    sharp, _ = s.ingest(dict(det("chair", 0, 0), crop="sharp", sharpness=150.0), 1.0)
    s.ingest(dict(det("chair", 0, 0), crop="sharper", sharpness=400.0), 2.0)
    assert s.objects[sharp].crop == "sharp"                          # sharp enough: kept
    s.set_caption(sharp, "A chair.")
    blurry, _ = s.ingest(dict(det("bed", 5, 0), crop="blurry", mask="m1", sharpness=20.0), 1.0)
    s.set_caption(blurry, "The image is blurry.")
    s.ingest(dict(det("bed", 5, 0), crop="even worse", sharpness=10.0), 2.0)
    assert s.objects[blurry].crop == "blurry"                        # not sharper: kept
    s.ingest(dict(det("bed", 5, 0), crop="clear", mask="m2", sharpness=90.0), 3.0)
    o = s.objects[blurry]
    assert (o.crop, o.mask, o.sharpness, o.caption) == ("clear", "m2", 90.0, None)   # replaced, to be described again
    assert s.next_to_caption(100.0).id == blurry


def test_how_an_object_was_observed():
    s = ObjectStore(Params(min_observations=1))
    oid, _ = s.ingest(dict(det("chair", 1.0, 0, score=0.6), distance=3.0, camera=[-2.0, 0.0], depth_points=40), 1.0)
    s.ingest(dict(det("chair", 1.2, 0, score=0.8), distance=1.5, camera=[1.1, -2.0], depth_points=80), 2.0)   # from the side
    s.ingest(dict(det("chair", 0.8, 0, score=1.0), distance=2.0, camera=[-1.0, 0.0], depth_points=60), 3.0)
    ob = s.to_dict(3.0, "map")["objects"][0]["observed"]
    assert ob["distance_min"] == 1.5 and abs(ob["distance_mean"] - 6.5 / 3) < 0.01
    assert ob["directions"] == 2 and ob["depth_points_mean"] == 60.0 and abs(ob["score_mean"] - 0.8) < 1e-6
    assert abs(ob["position_std"][0] - 0.163) < 0.001 and ob["position_std"][1] == 0.0
