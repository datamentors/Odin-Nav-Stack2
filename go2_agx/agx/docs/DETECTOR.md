# GPU detector: models, launch, topics

A selectable per-frame detector and tracker for the Go2 + Odin1 stack, with Florence-2 next to it as the on-demand
search. The YOLO panel commands (`list`, `go N`, `follow N`, `find`, `track`, `where`, `go to`) are in
`go2_agx/README.md` §3; the service's HTTP API is in the header of `services/detector_service.py`.

## 1. How the pieces fit

```
text query ──► Florence-2 (on demand, ~1 s, any phrase) ──► box ──┐
            └► YOLOE "find …" (every frame, open vocabulary) ─────┤
                                                                  ▼
camera ─► per-frame DETECTOR (yolov5 | rfdetr | yoloe) ─► TRACKER (none | iou | botsort | botsort_reid | sam2)
                                                                  ▼
                                    depth ─► 3D ─► /perception/* and /yolo_* topics
```

- **First detection:** Florence-2 is the slow, on-demand search for any phrase; YOLOE is the fast option for words you
  give it, on every frame.
- **Per-frame detector:** the light model that runs on every camera frame.
- **Tracker:** gives every detection an ID across frames, or (SAM 2) follows one object given by a box or a class name.
- **Target:** the one tracked object to follow, picked with a box, a class name or a track ID. Picked with a class, it
  is re-acquired by the service after a loss (§3).
- **Appearance:** for every tracked object, once (the first frame of its track), an OpenCLIP embedding, its image and
  its mask, for the semantic map (`go2_agx/agx/docs/SEMANTIC_MAP_OBJECT.md`). Within a track the tracker already says it is the
  same object. With `TRACKER=none` there are none; with `sam2`, only for the followed object.

## 2. Launching

The order matters (AGX layout; in single-machine mode run the AGX steps on the Go2 with `same` instead of `go2`; the
whole stack: `go2_agx/README.md` §7):

1. Go2: the ROS master container, `~/odin_nav_stack/drv0144/start_odin_remote.sh`
2. AGX: the Odin1 driver and the depth image (the autostart service does this at boot), `~/odin_test/start_odin_agx.sh go2`
   then `~/odin_test/start_depth_agx.sh`
3. AGX: the detector, `~/odin_test/start_yolo_gpu_agx.sh`
4. AGX, optional: Florence-2, `~/odin_test/start_perception_agx.sh`
5. Go2: ONS2 with the detector on the AGX, `~/ons2_docker/ons2_start.sh --map=<map> --with-yolo-agx` (add
   `--with-cloud` for the cloud link). The semantic maps follow `SEMANTIC_MAP` in `network.env` (`object`,
   `embedding`, `object+embedding`, `none`): the object map starts here with ONS2, the dense map with the detector

| Process | Container | What |
|---|---|---|
| `yolosvc` | `odin-gpu` | `detector_service.py`: detector + tracker + OpenCLIP, HTTP on `127.0.0.1:8750` |
| `yolo` | `odin-agx` | `detector_node.py`, ROS node `/yolo_detector`: the topics below |
| `florence`, `capture`, `relay` | `odin-gpu` / `odin-agx` | Florence-2 service (also `/caption` for `CAPTIONER=florence`), frame server, Foxglove relay |

```bash
curl -s http://127.0.0.1:8750/health                                  # detector, tracker, ms per image
tail -f ~/odin_test/logs/agx/yolo.log ~/odin_test/logs/gpu/yolosvc.log
~/odin_test/stop_yolo_gpu_agx.sh
GO2_SSH=local ./go2_agx/test_stack.sh all                             # full check on the Go2 (CLOUD=1: cloud too)
```

## 3. Selecting the models

`~/.config/go2_agx/detector.env` on the machine that runs the detector (from `go2_agx/detector.env.example`; the
watchdog and autostart read it too). For one start only: `start_yolo_gpu_agx.sh --detector yoloe --tracker botsort
--captioner florence`.

```bash
DETECTOR=yolov5          # yolov5 | rfdetr | yoloe | none
TRACKER=none             # none | iou | botsort | botsort_reid | sam2  (botsort or iou for the semantic map)
CAPTIONER=florence       # none | florence: a description of each semantic-map object's image
```

| `DETECTOR` | What | Model file |
|---|---|---|
| `yolov5` | YOLOv5l, 80 COCO classes, TensorRT | `~/odin_test/yolo_trt/yolov5l_fp16.engine` (required: `yolo_trt/get_weights.sh` + `yolo_trt/build_engine.sh`) |
| `rfdetr` | RF-DETR Large, COCO, TensorRT | `~/odin_test/models/rfdetr_large_fp16.engine` |
| `yoloe` | YOLOE-11s seg: any words, with masks | `~/odin_test/models/yoloe-11s-seg.pt` and its text encoder `mobileclip_blt.ts` |
| `none` | no per-frame detector: with `TRACKER=sam2`, SAM 2 alone follows an object started on a box (Florence-2 `track N`); when it loses it, search again with Florence-2 | — |

| `TRACKER` | What | Model file |
|---|---|---|
| `none` | detections only | — |
| `iou` | an ID per detection (simple) | — |
| `botsort` | BoT-SORT, compensates for camera motion | — |
| `botsort_reid` | BoT-SORT + appearance re-identification (keeps IDs through occlusions) | `~/odin_test/models/osnet_x0_25_msmt17_fp16.engine` |
| `sam2` | SAM 2.1 tiny with its video memory, at 512 px: follows one object given by a box or a class name, with a mask | `~/odin_test/models/sam2.1_hiera_tiny.pt` |

Always loaded: OpenCLIP ViT-B/32 (LAION-2B), `~/odin_test/models/open_clip_vit_b_32_laion2b.bin`. A better embedder
at about the same cost is SigLIP 2 ViT-B/32 (follow-up 7 in `go2_agx/agx/docs/SEMANTIC_MAP_OBJECT.md`: an `EMBEDDER` choice,
with the semantic map's thresholds measured again for it).

| `CAPTIONER` | What |
|---|---|
| `none` | no captions |
| `florence` | Florence-2's most descriptive caption (`<MORE_DETAILED_CAPTION>`) of the object's image, by the Florence-2 service (`start_perception_agx.sh`; the model it already has loaded, no second copy). About 0.1-0.2 s per object on a laptop GPU, ~0.5-1 s on the Orin, once per semantic-map object, never on the per-frame path. Florence-2 *large* would describe better (more slowly); a small VLM (SmolVLM, Moondream2, Qwen2.5-VL) would be another captioner in `captioners.py`, in its own venv (it needs a newer `transformers` than Florence-2's) |

The `odin-gpu` image (`docker/Dockerfile.gpu`) has every package. The model files come with the robot's setup;
TensorRT engines are built on that device and only load with its TensorRT version (only YOLOv5's has a build script
here).

Fixed in the code:

| Setting | Value | Where |
|---|---|---|
| confidence | 0.25 at start; live: `/yolo/set_conf` | `detector_node.py` |
| image the models get | the camera image downsampled to the detector's input size (640 px for YOLOv5 / YOLOE; RF-DETR: its engine's square size); live: `/perception/set_scale` (% of the camera image, 0 = auto). Boxes, masks, 3D and `/perception/debug_image` stay at 1600 × 1296 (`/yolo_debug_image`: 800 px wide) | `detector_node.py` |
| following a class | once a target is picked with a class: that class is detected down to 0.1, and after 5 frames without the target its best detection ≥ 0.2 becomes the target again (the detectors score a suitcase or a far chair well below 0.25) | `detector_service.py` |
| target box in the past | matched against the tracks of the frame closest to its time stamp (5 s kept): a Florence-2 box from a few seconds earlier still picks the right track | `detector_service.py` |
| BoT-SORT | new tracks from 0.35, first association from 0.3 (BoxMOT's 0.62 is tuned for pedestrian benchmarks and left most suitcases and chairs without a track) | `trackers.py` |
| SAM 2 | tiny at 512 px (~4× less compute than 1024); dropped after 30 frames out of view or 50 without a confirming detection | `trackers.py` |
| object image | box + 10 % border, at most 256 px | `perception_core/perception.py` |

## 4. Inputs

| Topic | Type | Description |
|---|---|---|
| `/odin1/image/undistorted` | `sensor_msgs/Image` | camera frames; only the newest is processed |
| `/odin1/depth_img_competetion` | `sensor_msgs/Image` | lidar depth projected into the same image, used for 3D |
| `/yolo/set_conf` | `std_msgs/Float32` | confidence threshold, live |
| `/perception/set_scale` | `std_msgs/Float32` | model image size in % of the camera image, live (0 = auto) |
| `/perception/query` | `std_msgs/String` | YOLOE only: `"chair, extinguisher"` replaces the list, `"+backpack"` adds, `"-chair"` removes (YOLO panel: `find …`) |
| `/perception/target/select` | `std_msgs/String` (JSON) | pick the target: `{"box":[x1,y1,x2,y2],"stamp":s,"name":"chair"}`, `{"name":"person"}`, `{"track_id":3}` or `{"clear":true}` (YOLO panel: `track …`) |
| `/perception/embed_text` | `std_msgs/String` | a text to embed (the semantic map's queries); answer on `/perception/text_embedding` |
| `/perception/caption_request` | `std_msgs/String` (JSON) | `{"id", "crop"}`: an object's image to describe (the semantic map); answer on `/perception/caption` |
| `/florence/command` | `std_msgs/String` | Florence-2 search (`chair`, `far chair`…), then `track N` / `untrack` |

## 5. Outputs

The mask image and the debug overlay are only made while someone subscribes.

| Topic | Type | Description |
|---|---|---|
| `/perception/objects` | `std_msgs/String` (JSON) | everything per frame: name, class, score, 2D box, track ID, target flag, source, `mask_index`, 3D point (m), size (width, height, depth in m), `depth_points` (lidar points on its box); on the first frame of a track also the OpenCLIP `embedding` (512 float16, base64), the object's `crop` (JPEG, base64), its `sharpness` and its instance `mask` over the crop (PNG, when the model gives masks: YOLOE, SAM 2) |
| `/perception/detections` | `vision_msgs/Detection2DArray` | all 2D boxes, full-resolution pixels |
| `/perception/detections_3d` | `vision_msgs/Detection3DArray` | 3D centre in the camera frame plus width, height and depth (m), for objects with depth |
| `/perception/masks` (+ `/compressed`) | `sensor_msgs/Image` mono8 (PNG when compressed) | one mask image for all objects: pixel = `mask_index` of the object there, 0 = none (YOLOE, SAM 2) |
| `/perception/debug_image` (+ `/compressed`) | `sensor_msgs/Image` / `CompressedImage` | full-resolution camera frame with masks, boxes, `#ID class score distance`, target in red |
| `/perception/class_names` | `std_msgs/String` (latched) | `{id: name}` of the running detector; re-published when the YOLOE words change |
| `/perception/target_3d` | `geometry_msgs/PointStamped` | the target's 3D point in the camera frame |
| `/perception/target/status`, `/perception/query/status` | `std_msgs/String` (latched) | result of the last target selection / YOLOE query |
| `/perception/text_embedding` | `std_msgs/String` (JSON) | `{"text", "embedding"}` for a text sent to `/perception/embed_text` |
| `/perception/caption` | `std_msgs/String` (JSON) | `{"id", "caption"}` (null when the captioner failed or is `none`) for a `/perception/caption_request` |
| `/yolo/console` | `std_msgs/String` (latched) | the answers to confidence, image size, target and query changes |
| `/yolo_detections`, `/yolo_detections_3d`, `/yolo_class_names`, `/yolo_debug_image(/compressed)` | as upstream | the old topics, detector objects only, kept for the Foxglove bridge, `object_query_node`, `cloud_publisher` and the layout |
| `/florence/result`, `/florence/objects_3d`, `/inspection/annotated/compressed` | String, String (JSON), CompressedImage | Florence-2 answers, its objects with 3D point and 2D box, and its annotated image |

All 3D outputs are in the camera's optical frame: x right, y down, z forward. Track IDs only appear in the JSON and on
the debug image, because ROS 1 `vision_msgs` has no field for them.

## 6. Speed and known behaviour

- Laptop RTX 5070, per frame in the service: YOLOE 4.5 ms, + BoT-SORT 9 ms, + once-per-track OpenCLIP 9.4 ms on
  average; Florence-2 0.16-0.21 s. The AGX Orin is roughly 5-6× slower (Florence-2 takes ~1 s there), so ~50-70 ms:
  real time at the camera's 10 Hz. Check on the robot with `/health`.
- Re-ID keeps IDs through short occlusions (~4 s) but does not recognise a person who comes back somewhere else.
- `sam2` runs SAM 2's video model one frame at a time (`track_step`) with a small memory: the prompt frame, the two
  latest re-anchor frames and the last 16 frames. SAM 2's own object score says when the object is out of view. A
  detector box of the same class confirms the object and re-prompts SAM 2 when they disagree (at most every 10 frames);
  with a class to follow it restarts on the next detection of that class after a drop.
- Closed-set detectors only know their classes: with YOLOv5, "sitting person" can only be found as "person" (Florence-2
  or YOLOE pick the posture; the class re-acquire then stays off because the phrase is not a class).
- YOLOE runs in PyTorch (a TensorRT export would fix its classes). With `yoloe` the indoor ignore list is not applied.
  Its prompts are lost when the service restarts (`find …` again).
- Licences: YOLOv5, Ultralytics (YOLOE) and BoxMOT (BoT-SORT) are AGPL-3.0; RF-DETR and SAM 2 are Apache-2.0;
  OpenCLIP is MIT.

## 7. Files

The same layout for every GPU feature (the detector here, the embedding semantic map in `SEMANTIC_MAP_EMBED.md`): the
models in `models/`, one HTTP service in `services/`, one ROS node in `nodes/`, the ROS-free logic in `perception_core/`,
one start / stop script pair. Paths from `go2_agx/agx/` (= `~/odin_test/` on the robot):

| File | What |
|---|---|
| `services/detector_service.py` | GPU service (Python 3.10, CUDA): HTTP API `/detect`, `/target`, `/classes`, `/embed_text`, `/caption`, `/info`, `/health`, plus the older `/names` and `/infer` (dev's ROS 2 `yolo_detector` uses them) |
| `services/http_service.py` | the HTTP side shared by the GPU services (route table, errors, model thread) |
| `models/detectors.py` | YOLOv5, RF-DETR, YOLOE behind one interface (model files) |
| `models/trackers.py` | IoU, BoT-SORT, SAM 2 behind one interface |
| `models/embedder.py` | OpenCLIP embeddings of object images and texts |
| `models/captioners.py` | captioners behind one interface: `none`, `florence` (the Florence-2 service's `/caption`) |
| `nodes/detector_node.py` | ROS 1 node (Python 3.8, no torch): only messages; the per-frame work (box → 3D, masks, crops, debug image) is in `perception_core/` |
| `perception_core/service.py` | the nodes' client of the GPU services and their ports |
| `start_yolo_gpu_agx.sh`, `stop_yolo_gpu_agx.sh` | start / stop the service (process `yolosvc`) and the node (process `yolo`) |
| `setup_models.py` | downloads and prepares every model (weights, ONNX, TensorRT engines, the embedding map's cache) with its license and link; one function per model, all by default |
| `models/tests/`, `services/tests/` | offline tests, no GPU or ROS (a scripted fake detector, a fake encoder for the embedding map): `PYTHONPATH=go2_agx/agx:go2_agx/third_party/RayFronts python3 -m pytest go2_agx/agx` (also runs `perception_core/tests`) |
