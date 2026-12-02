# Dense open-vocabulary map (RayFronts)

A dense semantic layer next to the object map (`go2_agx/semantic_map`), laid out as the GPU detector: the torch
part here in `detector/` (same container and venv as `detector_service.py`), the ROS-free numpy part in
`perception_core/semantic_grid.py` (as `object_store.py`). Every 10 cm voxel
holds what the camera saw there as a language-aligned feature, so the map is queried by any text (objects, regions,
materials), not only by the detector's objects.

Built on [RayFronts](https://github.com/RayFronts/RayFronts) (IROS 2025, MIT), used as a library from the git
submodule `go2_agx/third_party/RayFronts`; nothing of it is copied. `dense_map.py` only adapts our data:

| RayFronts | Ours |
|---|---|
| `NARadioEncoder` (RADIO v2.5-B + SigLIP, torch hub) | the Odin1 undistorted image, resized to 640 x 512 |
| `SemanticVoxelMap.process_posed_rgbd(rgb, depth, pose)` | the pcd2depth lidar depth image (same pixels, reduced 4x keeping the nearest return: the lidar is sparse), the `map <- camera_link` TF (OpenCV optical frame, as RayFronts expects) |
| `text_query(labels, softmax=True)` | `relevancy(text)`: the text against generic labels ("wall", "floor", "object"...), as LERF; `text_features(text)`: the same query for the semantic grid |

## Semantic grid (`perception_core/semantic_grid.py`, numpy only, CPU)

The voxels collapsed into the cells of the occupancy grid: x, y are exactly the `/map` cells (its origin,
resolution, width, height), z is in 20 cm bins from the floor. Only seen cells and bins are stored (sparse): the
feature in fp16 and its weight (observations). A query takes `text_features(text)` (the only GPU step), scores every
entry on the CPU, keeps the best bin per cell (`relevancy_map`: height x width, aligned with `/map`, publishable as a
`nav_msgs/OccupancyGrid` with `/map`'s info via `occupancy_data`) and returns as goal the densest relevant region
(not one stray cell). Saved as one `.npz` next to the map.

Not used: RayFronts' full `SemanticRayFrontiersMap` (semantics beyond the depth range) needs its patched OpenVDB
build; the plain PyTorch voxel map has the same encoder and queries within the lidar range.

## On the robot (ROS 1)

Two processes, as the GPU detector, started with it when `SEMANTIC_MAP` in `network.env` is `embedding` or
`object+embedding` (`start_yolo_gpu_agx.sh` calls `start_dense_map_agx.sh`; by hand: `start_dense_map_agx.sh` /
`stop_dense_map_agx.sh`). Needs the Odin1 driver and the depth image; queries need ONS2's map_server (`/map`).

| Process | Container | Does |
|---|---|---|
| `dense_map_service.py` (densesvc) | odin-gpu, 127.0.0.1:8760, the detector's venv | RayFronts voxel map, the semantic grid, the queries |
| `dense_map_node.py` (densemap) | odin-agx (Python 3.8, no torch) | a keyframe every 0.5 s (image, lidar depth, TF map <- camera_link) to the service; `/map` geometry; the topics |

| Topic | Type | |
|---|---|---|
| `/map/semantic/query` | std_msgs/String (in) | a text: "suitcase", "a wooden floor" |
| `/map/semantic/relevancy` | nav_msgs/OccupancyGrid (latched) | the last query per `/map` cell: 0-100, -1 never seen; the same info as `/map`, so it overlays it in RViz / Foxglove |
| `/map/semantic/query/result` | std_msgs/String JSON | `{"text", "goal": [x, y] or null, "best", "relevant_cells"}` (map frame) |
| `/map/semantic/command` | std_msgs/String (in) | `save` (to `~/odin_test/dense_maps/<date>/`: `semantic_grid.npz`, `dense_map.pt`) or `clear` |

The features themselves are not published: ~185 MB, no standard message, and no other consumer; they are saved.
## Environment: the detector's venv plus four packages

RayFronts runs in the same venv as `detector_service.py` (Odin-perception: torch, timm, einops, transformers,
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
from dense_map import DenseMap, pose_matrix
from perception_core.semantic_grid import SemanticGrid
dm = DenseMap(K, (1296, 1600))           # K: perception_core.geometry.load_intrinsics()
dm.add_frame(bgr, depth_m, map_T_camera) # per keyframe (~2 Hz)
sg = dm.to_grid(SemanticGrid(map_origin_xy, map_resolution, map_width, map_height, z_min=floor_z))
rmap = sg.relevancy_map(sg.relevancy(dm.text_features("suitcase").cpu().numpy()))
sg.goal(rmap)                            # ((x, y) in map, relevancy) or None
```

## Tests

```bash
PYTHONPATH=go2_agx/agx:go2_agx/agx/detector:go2_agx/third_party/RayFronts python3 -m pytest go2_agx/agx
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
the grid is built), `/map/semantic/relevancy` with exactly `/map`'s geometry. The answers vary between runs (other
keyframes, and the PCA is fitted on the first one): "person" and "robot" were found in one run and not in another.
The bag's images carry the earlier demo's overlay (text, boxes), which slightly pollutes the features.

## Open points

- Commercial encoder: move to C-RADIOv3-B (NVIDIA Open Model License; `model_version="c-radio_v3-b"`,
  `lang_model="siglip2"` in `dense_map.load_encoder`). Its SigLIP2 text tower needs `transformers` >= 4.49, but the
  venv pins 4.46.3 because Florence-2's remote code breaks from 4.47 on (odin-perception's requirements.txt). Needs a
  proper environment first: either Florence-2 on the native `transformers` implementation, or the dense map service
  in its own venv; then re-check the detectors, trackers, embedder and Florence-2.

- yolo_cmd_bridge's `go to`: ask `/map/semantic/query` when the object map has no match.
- Fit the PCA on several keyframes (not only the first) for stable answers.
- Memory: a codebook (k-means of the features, 1 byte per entry) would bring the grid from ~185 MB to ~1 MB.
- Speed and memory on the AGX next to the detector service; RADSeg (RayFronts' newer encoder) as an option.
