# Embedding semantic map (dense, RayFronts)

A dense semantic layer next to the object map (`SEMANTIC_MAP_OBJECT.md`), laid out as the GPU detector
(`DETECTOR.md` §7). Every 10 cm voxel holds what the camera saw there as a language-aligned feature, so the map is
queried by any text (objects, regions, materials), not only by the detector's objects.

| File (from `go2_agx/agx/`) | What |
|---|---|
| `models/dense_encoder.py` | the torch side: RayFronts' encoder and voxel map fed with our keyframes; a text's features |
| `services/semantic_map_embed_service.py` | the GPU service (odin-gpu, :8760, the detector's venv): keyframes in, queries out |
| `nodes/semantic_map_embed_node.py` | the ROS 1 node (odin-agx, Python 3.8): keyframes, `/map`, the topics |
| `perception_core/semantic_grid.py` | the ROS-free, torch-free part: the keyframe sizes and the grid in the `/map` cells |
| `start_semantic_map_embed_agx.sh`, `stop_semantic_map_embed_agx.sh` | start / stop the service (process `embedsvc`) and the node (process `embed`) |
| `models/tests/test_dense_encoder.py`, `perception_core/tests/test_semantic_grid.py` | offline tests (a fake colour encoder) |

Built on [RayFronts](https://github.com/RayFronts/RayFronts) (IROS 2025, MIT), used as a library from the git
submodule `go2_agx/third_party/RayFronts`; nothing of it is copied. `models/dense_encoder.py` only adapts our data:

| RayFronts | Ours |
|---|---|
| `NARadioEncoder` (RADIO v2.5-B + SigLIP, torch hub) | the Odin1 undistorted image, resized to 640 x 512 by the node |
| `SemanticVoxelMap.process_posed_rgbd(rgb, depth, pose)` | the pcd2depth lidar depth image, reduced 4x by the node keeping the nearest return (the lidar is sparse; <= 8 m), and the `map <- camera_link` TF (OpenCV optical frame, as RayFronts expects). A keyframe is ~1.2 MB instead of ~14 MB |
| `text_query(labels, softmax=True)` | `text_features(text)`: the text and generic labels ("wall", "floor", "object"...), compared by the semantic grid as LERF does |

## Semantic grid (`perception_core/semantic_grid.py`, numpy only, CPU)

The voxels collapsed into the cells of the occupancy grid: x, y are exactly the `/map` cells (its origin,
resolution, width, height), z is in 20 cm bins from the floor. Only seen cells and bins are stored (sparse): the
feature in fp16 and its weight (observations). A query takes `text_features(text)` (the only GPU step), scores every
entry on the CPU, keeps the best bin per cell (`relevancy_map`: height x width, aligned with `/map`, publishable as a
`nav_msgs/OccupancyGrid` with `/map`'s info via `occupancy_data`) and returns as goal the densest relevant region
(not one stray cell). The service rebuilds it from the voxels at most every 5 s (a rebuild takes seconds), so a
query sees keyframes up to 5 s old. Saved as one `.npz` next to the map.

Not used: RayFronts' full `SemanticRayFrontiersMap` (semantics beyond the depth range) needs its patched OpenVDB
build; the plain PyTorch voxel map has the same encoder and queries within the lidar range.

## On the robot (ROS 1)

Two processes, as the GPU detector: `start_semantic_map_embed_agx.sh` / `stop_semantic_map_embed_agx.sh`, run by the
AGX autostart when `SEMANTIC_MAP` in `network.env` is `embedding` or `object+embedding` (the watchdog relaunches them
like the detector's). Needs the Odin1 driver and the depth image; queries need ONS2's map_server (`/map`).

| Process | Container | Does |
|---|---|---|
| `embedsvc` (`python -m services.semantic_map_embed_service`) | odin-gpu, 127.0.0.1:8760, the detector's venv | RayFronts voxel map, the semantic grid, the queries |
| `embed` (`nodes/semantic_map_embed_node.py`) | odin-agx (Python 3.8, no torch) | a keyframe every 0.5 s (image, reduced lidar depth, TF map <- camera_link) to the service; `/map` geometry; the topics |

| Topic | Type | |
|---|---|---|
| `/map/semantic/embed/query` | std_msgs/String (in) | a text: "suitcase", "a wooden floor" |
| `/map/semantic/embed/relevancy` | nav_msgs/OccupancyGrid (latched) | the last query per `/map` cell: 0-100, -1 never seen; the same info as `/map`, so it overlays it in RViz / Foxglove |
| `/map/semantic/embed/query/result` | std_msgs/String JSON | `{"text", "goal": [x, y] or null, "best", "relevant_cells"}` (map frame) |
| `/map/semantic/embed/command` | std_msgs/String (in) | `save` or `clear` |

The same conventions as the object map (`/map/semantic/object/*`). Each run saves to
`~/odin_test/semantic_maps/<YYYYmmdd_HHMMSS>/` (`semantic_grid.npz`, `dense_map.pt`, written by the service, each to
a temporary file first) on `save` and when the node stops. The features themselves are not published: ~185 MB, no
standard message, and no other consumer; they are saved.

## Environment: the detector's venv plus four packages

RayFronts runs in the same venv as `services/detector_service.py` (Odin-perception: torch, timm, einops, transformers,
open_clip, hydra, pandas are already there). Added on top (RayFronts' package `__init__` imports all its modules,
hence the last three):

```bash
pip install torch_scatter -f https://data.pyg.org/whl/torch-<torch version>+<cuda>.html   # e.g. torch-2.11.0+cu128
pip install segment-anything scikit-image rerun-sdk
```

`install.sh` copies RayFronts to `~/odin_test/RayFronts`; the start script puts it and `~/odin_test` (for
`perception_core`) on `PYTHONPATH`. The weights (RADIO v2.5-B from torch hub, the SigLIP text tower from Hugging
Face) are prepared once by `setup_models.py` into `~/odin_test/models/dense_map/` and loaded from there offline.
Not in the `odin-gpu:go2` image yet, and not tried on the AGX: torch_scatter has no Jetson wheel (built from source
there).

**License: RADIO v2.5-B is non-commercial** (NVIDIA Source Code License-NC). The commercial C-RADIOv3 models carry a
SigLIP2 adaptor instead, whose text tower needs a newer `transformers` than the venv's (Florence-2 depends on it).

## Use

```python
from models.dense_encoder import DenseMap
from perception_core.semantic_grid import DEPTH_STRIDE, MAX_DEPTH, SemanticGrid
from perception_core import geometry as G
d = G.reduce_depth(depth_m, DEPTH_STRIDE, MAX_DEPTH)          # semantic_grid's constants, as the node does
dm = DenseMap(G.scale_intrinsics(G.load_intrinsics(), d.shape[1] / depth_m.shape[1], d.shape[0] / depth_m.shape[0]))
dm.add_frame(bgr, d, G.pose_matrix(t, q))                     # per keyframe (~2 Hz); pose: map <- camera optical
sg = dm.to_grid(SemanticGrid(map_origin_xy, map_resolution, map_width, map_height, z_min=floor_z))
rmap = sg.relevancy_map(sg.relevancy(dm.text_features("suitcase")))
sg.goal(rmap)                                                 # ((x, y) in map, relevancy) or None
```

## Tests

```bash
PYTHONPATH=go2_agx/agx:go2_agx/third_party/RayFronts python3 -m pytest go2_agx/agx
```

Memory: the encoder outputs language-aligned (SigLIP) features; each voxel keeps them PCA-reduced to 128 by RayFronts'
`PcaCompressor` (the text is reduced by the same PCA), lidar returns past 8 m are dropped, and queries run over
chunks of voxels (RayFronts' `compute_cos_sim` broadcasts all voxels at once).

## Bag demo (go2_odin1_demo.bag, 98 s, every 5th frame)

| | |
|---|---|
| Mapping | 197 frames -> 694 k voxels (10 cm), 40 ms/frame, 3.4 GB GPU peak (RTX 5070 laptop) |
| Grid | `/map` 625 x 496 cells at 5 cm, 12 bins of 20 cm: 724 k entries in 161 k cells, 185 MB RAM, 85 MB file, built in 4 s |
| Query | grid ~0.3 s on the CPU; voxels ~0.5 s on the GPU (generic labels encoded once) |

The grid's goals land on the objects (the suitcase, the chair by the bed, the robot; "person" found where the voxel
query missed it), since the densest region is chosen. Generic words ("table", "door", "sofa") light up large areas.
Through ROS (the bag replayed in real time, the node in the noetic image, the service on the host GPU): ~90
keyframes mapped (125 ms per keyframe including the 14 MB transfer), queries answered in ~1 s (4 s for the first:
the grid is built), `/map/semantic/embed/relevancy` with exactly `/map`'s geometry. The answers vary between runs (other
keyframes, and the PCA is fitted on the first one): "person" and "robot" were found in one run and not in another.
The bag's images carry the earlier demo's overlay (text, boxes), which slightly pollutes the features.

## Open points

- Commercial encoder: move to C-RADIOv3-B (NVIDIA Open Model License; `model_version="c-radio_v3-b"`,
  `lang_model="siglip2"` in `models/dense_encoder.load_encoder`). Its SigLIP2 text tower needs `transformers` >= 4.49, but the
  venv pins 4.46.3 because Florence-2's remote code breaks from 4.47 on (odin-perception's requirements.txt). Needs a
  proper environment first: either Florence-2 on the native `transformers` implementation, or the dense map service
  in its own venv; then re-check the detectors, trackers, embedder and Florence-2.

- yolo_cmd_bridge's `go to`: ask `/map/semantic/embed/query` when the object map has no match.
- Fit the PCA on several keyframes (not only the first) for stable answers.
- Memory: a codebook (k-means of the features, 1 byte per entry) would bring the grid from ~185 MB to ~1 MB.
- Speed and memory on the AGX next to the detector service; RADSeg (RayFronts' newer encoder) as an option.
