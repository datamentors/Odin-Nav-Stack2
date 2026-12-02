# Object semantic map

Keeps every object the detectors see in the **map frame**, with its label, size, appearance, image and a
description of it; answers
text queries ("the white suitcase") and saves itself to disk. Not in it yet: relations ("the chair near the table") and
loading a saved map (see [Next](#next)). Its sibling, the dense embedding map of everything the camera saw, is in
`SEMANTIC_MAP_EMBED.md`; both use the topics `/map/semantic/<object|embed>/...` and the commands `save` / `clear`.

```
GPU detector (AGX) ── /perception/objects ─────────┐                         ┌─► /map/semantic/object/objects  (JSON, latched, 1 Hz)
Florence-2 relay   ── /florence/objects_3d ────────┤                         ├─► /map/semantic/object/markers  (RViz / Foxglove)
TF map <- camera (at the photo's time) ────────────┼─► semantic_map_object ──┼─► /map/semantic/object/query/result (best first)
/map/semantic/object/query ("the white suitcase") ─┤          node           └─► SEMANTIC_MAP_DIR/<run>/  (saved map)
/map/semantic/object/command ("save" | "clear") ───┤
/map (only for the saved top view) ────────────────┘   text embeddings: /perception/embed_text -> /perception/text_embedding
```

## Files

| File (from `go2_agx/agx/`) | What |
|---|---|
| `nodes/semantic_map_object_node.py` | the ROS 1 node (Python 3.8, container `ons2-go2` on the Go2): only messages, TF and files |
| `perception_core/object_store.py` | the objects: matching, merging, expiry, queries |
| `perception_core/geometry.py`, `perception.py` | camera → map; decoding the detector's embeddings |
| `perception_core/debug_bev_image.py` | the top view of the saved map (`bev.png`) |
| `perception_core/tests/` | offline tests: `PYTHONPATH=go2_agx/agx:go2_agx/third_party/RayFronts python3 -m pytest go2_agx/agx` |

## Run

Set `SEMANTIC_MAP=object` (or `object+embedding`, with the embedding map too) in `~/.config/go2_agx/network.env`, then
on the Go2, with the GPU detector running on the AGX (`start_yolo_gpu_agx.sh`) and the lidar depth image
(`start_depth_agx.sh`):

```bash
~/ons2_docker/ons2_start.sh --map=<map> --with-yolo-agx
```

It runs in the tmux window `semmap` (log `~/ons2/logs/semantic_map_object.log`). In Foxglove or RViz, add
`/map/semantic/object/markers` to the 3D panel on top of `/map`. By hand, inside `ons2-go2`:

```bash
PYTHONPATH=~/ons2/go2_agx/agx python3 ~/ons2/go2_agx/agx/nodes/semantic_map_object_node.py _classes:=suitcase _save_dir:=~/ons2/semantic_maps
rostopic echo -n1 /map/semantic/object/objects/data | python3 -m json.tool
rostopic pub -1 /map/semantic/object/command std_msgs/String "data: clear"    # or "save"
```

**Use a tracker** (`TRACKER=botsort` or `iou` in `detector.env`). The detector computes an object's appearance
embedding, image and mask once per track, so with `TRACKER=none` the map has no embeddings (queries by class only), no
appearance-based merging and no images; with `sam2` only the followed object gets them.

## How objects are made and updated

Every object of a `/perception/objects` frame with a 3D point, a score ≥ 0.4 and a distance ≤ 8 m:

1. **Into the map:** its camera point goes to the map with the TF at the **photo's time stamp** (30 s TF buffer). With
   no TF for that time it is dropped (`stats.no_tf`), never placed with the current pose.
2. **Matched** to a stored object, in this order:
   - the object its **track** points at (same source and track ID seen in the last 3 s, at most 1.5 m away);
   - else the best object **within 0.6 m**, position first. Candidates have its label (unless they look clearly
     different: OpenCLIP cosine < 0.6) or look the same (cosine ≥ 0.85, whatever the label: the detector flipping chair /
     couch). Best = 0.7 × closeness + 0.3 × look. Without an embedding to compare (Florence-2 objects; detections after a
     track's first frame) only objects with its label count, the nearest first. The thresholds were measured on the demo
     bag, crops 1 s apart: the same object 0.77-0.95, another object of the same class 0.56-0.86, of another class
     0.41-0.65;
   - else a **new object**.
3. **Updated:** position = score-weighted running mean (capped, so a moved object still follows); label = most votes
   (summed scores); size and appearance embedding are smoothed; the first image and mask are kept, unless the image
   is blurry or dark (variance of the Laplacian < 60; the clearly bad crops on the demo bag scored < ~50, sharp ones ~90
   and up): then a later sharper one replaces it (and is described again). New images come with new tracks only (once
   per track), so a blurry one is replaced when the object is picked up again.
4. **Published** after 5 sightings (half a second of detections at 10 Hz). People, dogs and cats (also prompt labels
   such as "person sitting") are forgotten 10 s after they were last seen, objects that never reached 5 sightings too;
   other objects stay until `clear` or a restart.
5. **Described:** once published, an object with an image is sent to the GPU detector's captioner (`CAPTIONER` in
   `detector.env`; `florence`: Florence-2's most detailed caption), one object at a time, never on the per-frame path;
   the answer is its `caption` (a failed one is asked again after a minute).

Florence-2 results go in the same way, with score 0.9 (Florence gives none). Times are message stamps everywhere, so a
replayed bag behaves like the live robot.

## `/map/semantic/object/objects`

```json
{"stamp": 1764240000.1, "frame_id": "map", "map": "restaurant", "count": 2, "stored": 3,
 "stats": {"frames": 812, "placed": 2310, "no_tf": 4, "skipped": 977},
 "objects": [
   {"id": 1, "label": "chair", "labels": {"chair": 31.2, "couch": 1.1}, "confidence": 0.84,
    "position": [3.02, 1.48, 0.31], "size": [0.52, 0.91, 0.48], "observations": 41, "map": "restaurant",
    "caption": "A chair is sitting on a hardwood floor. The chair has a black seat and a silver base.", "sharpness": 182.4,
    "observed": {"position_std": [0.06, 0.04, 0.02], "distance_min": 1.4, "distance_mean": 2.3, "directions": 3,
                 "depth_points_mean": 74.5, "score_mean": 0.81},
    "first_seen": 1764239950.2, "last_seen": 1764240000.1, "sources": ["YOLOE yoloe-11s-seg.pt (PyTorch FP16)", "florence"],
    "last": {"source": "YOLOE yoloe-11s-seg.pt (PyTorch FP16)", "track_id": 4, "box": [812, 540, 1004, 911],
             "distance": 2.1, "score": 0.86}}]}
```

- `position`: map frame, m: the object's centre ray at its nearest surface (`perception_core/geometry.py`).
- `size`: width, height, depth in m. Width and height: the box at the object's depth. Depth, rough: the lidar sees only
  the object's front, so twice the spread of its depths behind the nearest surface (points within its width, never more
  than its width). The markers draw it as an axis-aligned box (the object's heading is unknown).
- `map`: the map the object was first seen on (ONS2's `/map_planner/map_file_name`, set by `ons2_start.sh --map=`), so
  positions can be put on that SLAM map offline (rooms, floors: the stack has no such information).
- `caption`: the captioner's description of the object's image (null until it is described, or with
  `CAPTIONER=none`). It can be wrong on blurry or partial images; it is not used by queries yet.
- `sources`: the detector's description (`/perception/objects` `detector`) and/or `florence`.
- `count`: published objects; `stored`: all, including those not seen often enough yet.
- `sharpness`: of the object's image (variance of the Laplacian; < 60 = blurry or dark).
- `observed`: how it was observed, the raw material for an uncertainty estimate later: spread (standard deviation, m)
  of its raw positions, nearest and mean distance, from how many directions (of 8 sectors of 45° around it: few =
  its depth along the view is uncertain), mean number of lidar points on its box, mean detection score.
- Kept in the node, not in this JSON: the appearance embedding (for queries and matching), the image and mask
  (for the saved map).

## Queries

Send a text to `/map/semantic/object/query`; the answer comes on `/map/semantic/object/query/result`. The node gets the text's
OpenCLIP embedding from the GPU detector (within 3 s, else it matches by class only):

```bash
rostopic pub -1 /map/semantic/object/query std_msgs/String "data: 'the white suitcase'"
rostopic echo -n1 /map/semantic/object/query/result/data | python3 -m json.tool
```

```json
{"text": "the white suitcase", "by": "class + appearance",
 "matches": [{"id": 38, "label": "chair", "score": 0.30, "position": [-3.7, -5.5, 0.4], "size": [0.6, 0.9, 0.5],
              "observations": 57, "map": "restaurant"}]}
```

- **By class:** a label the object was detected as appears in the text (`chair`, `the chair by the window`).
- **By appearance:** cosine similarity of the text (embedded as "a photo of <text>") with the object's embedding.
  OpenCLIP ViT-B/32 scores the right object ~0.28-0.34 and the others ~0.20-0.27 on our crops, so without a class
  match an object needs ≥ 0.26 and to be within 0.05 of the best one. This also finds objects the detector labelled
  wrongly (on the demo bag, the suitcase YOLOE called "chair").
- **Score** = similarity, +0.1 when the class matches too; a class match without an embedding scores 0.36.

From the YOLO panel: `where <text>` lists the matches, `go to <text>` walks to the best one (`yolo_cmd_bridge.py`,
same goal rules as `go N`, also for objects out of view).

## Saving to disk

Set `SEMANTIC_MAP_DIR` in `~/.config/go2_agx/network.env` on the Go2 (the example has `$HOME/ons2/semantic_maps`; it
must be under `~/ons2`, the only folder the `ons2-go2` container sees; unset or empty = not saved). `ons2_start.sh`
passes it to the node as `~save_dir`. Each run writes one folder, every 30 s, on the `save` command and at shutdown:

```
<SEMANTIC_MAP_DIR>/<YYYYmmdd_HHMMSS>/
  semantic_map.json    the objects document without "stats", plus "bev": "bev.png"; each object has
                       "crop": "crops/<id>.jpg" and "mask": "crops/<id>_mask.png" (or null)
  crops/<id>.jpg       the object's image: box + 10 % border, at most 256 px (the first, or a sharper one)
  crops/<id>_mask.png  its instance mask over that image, 0 / 255 (YOLOE, SAM 2; none from box-only detectors)
  bev.png              top view: objects (circles coloured by label, "#id label (sightings)"; faded when not seen for
                       30 s) and the robot on /map (without /map: a 1 m grid)
```

Images of objects that were forgotten are removed at the next save.

## Settings

Two node parameters: `~classes` (comma-separated labels to keep, empty = all) and `~save_dir` (above). Everything else
is fixed in the code, with the values given in [How objects are made](#how-objects-are-made-and-updated) and
[Queries](#queries): `semantic_map_node.py` (score, range, rates, waits) and `perception_core/object_store.py`
(`Params` and the query thresholds).

## Origin

`object_store.py` is adapted from the scene-graph store of
[go2-semantic-nav](https://github.com/yusufdxb/go2-semantic-nav) (MIT, see its header). Differences: matching by track
first, then position, label and appearance (theirs gates on appearance, cosine ≥ 0.8, at 0.5 m); weighted positions;
people expire, other objects stay; message time stamps only. Its relation and grounding code is not ported (its
directional relations are inverted and measured on the map axes); our queries are a simpler grounding: class +
OpenCLIP similarity, no relations.

## Next

1. **Loading a saved map at start** (the Odin1 relocalization keeps the map frame fixed across runs).
2. **Spatial relations** ("the chair near the table") from the stored positions, also in `where` / `go to`.
3. **Object point clouds.** Each object has one point and a rough box; most semantic mapping methods keep a point cloud
   per object. A first version needs no ICP: the Odin1 SLAM pose already registers the frames, so the detector node
   would send the lidar depth points inside each object's mask (eroded, near the object's depth) and the store would
   accumulate them in the map frame as a voxel set (2-5 cm): a proper 3D box, a PointCloud2 for RViz and .ply files in
   the saved map (about 1-2 days; masks needed on most frames, not once per track). The lidar is sparse (tens to
   hundreds of points per object at 1-3 m): enough for shape and approach side, not for grasping; obstacle avoidance
   already uses the full cloud.
4. **Removing objects that are gone** (today objects other than people stay until `clear` or a restart). Count a miss
   when the camera should see an object and the detector does not report it; mark it missing, then remove it after
   several misses over a few seconds (about a day, plus tuning). "Should see it": in view and range (0.5-4 m), not
   hidden (the lidar depth at its pixel is not closer than the object), and its label is one the detector currently
   looks for (YOLOE prompts change; Florence-2 objects are never re-detected). The hidden check needs depth on the Go2:
   the detector node would add a small coarse depth grid (e.g. 80 × 65, a few KB) to each frame; without it, an object
   behind a wall would look gone.
5. **Moving objects: history and status.** Today an object has one smoothed position; a moved object drifts there or
   becomes a second object (merging is within 0.6 m). Keep a short position history per object (a few entries with
   times), mark it `moved` when a new position is far from the old one and the old spot is seen empty (item 4), and give
   objects a status (`present`, `moved`, `missing`) with the time of the change, so "where was the suitcase" and "what
   moved" can be answered.
6. **Structured attributes and usefulness tags with a question-answering VLM.** Captions are free text. A small VLM
   (SmolVLM, Moondream2, Qwen2.5-VL; another captioner in `go2_agx/agx/models/captioners.py`, in its own venv)
   answering fixed questions about the object's image would add fields: colour, material, state (open / closed,
   on / off), and tags for the robot: movable, graspable, openable, hazard. Once per object, like the caption.
7. **A better embedder: SigLIP 2 ViT-B/32** (Apache-2.0) instead of OpenCLIP ViT-B/32. Better text matching
   (published zero-shot ImageNet ~74 % vs ~66 %) and better at telling two objects of the same class apart, at about the
   same cost (64 image tokens at 256 px vs 49); OpenCLIP loads it, so mostly a model name in
   `go2_agx/agx/models/embedder.py` plus its local tokenizer files (the robot is offline). Best as an `EMBEDDER` choice
   (`none` | `clip` | `siglip2`, like `DETECTOR` / `TRACKER` / `CAPTIONER`), SigLIP 2 by default. Its similarity scores
   sit in a different range: the query thresholds (0.26 / 0.05 / +0.1) and the merge thresholds (0.85 / 0.6) must be
   measured again on our crops, per embedder (about half a day). DINOv2 ViT-S/14 separates instances better still
   (measured on the demo bag: same-vs-other-of-the-same-class AUC 0.93 vs 0.85 for our CLIP) but has no text side.

3, 4 and 5 need a real recording from the robot to check (the test bag's depth is estimated from video).
