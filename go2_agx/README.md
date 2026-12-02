# ONS2 on a Unitree Go2 with the Odin1 on a Jetson AGX Orin

This branch adapts **Odin Navigation Stack 2 (ONS2)** to a Unitree Go2 where the Odin1 sensor and the
perception models run on an external **NVIDIA Jetson AGX Orin**, while navigation runs on the Go2's own computer.
It adds a GPU object detector (YOLOv5l, RF-DETR or open-vocabulary YOLOE, optional tracker, §5.1), open-vocabulary search with Florence-2, "go to" / "follow" commands from Foxglove,
extra safety limits for walking among people, and automatic recovery of the sensor pipeline.

Everything upstream keeps working: the changes are a new robot profile, new scripts and launch files, and one
small fix in an upstream file. Based on upstream commit `19654eb`.

---

## 1. Architecture

```mermaid
flowchart LR
  subgraph AGX["Jetson AGX Orin"]
    subgraph AC["one container: odin-agx (ROS 1 Noetic)"]
      O1["Odin1 driver<br/>(USB 3)"]
      D["pcd2depth<br/>(depth image)"]
      Y["YOLO node + Florence-2<br/>frame server and relay"]
    end
    G["GPU model services<br/>detector (YOLOv5l / RF-DETR / YOLOE + tracker), Florence-2<br/>(container odin-gpu; Florence-2 also on the host)"]
    W["watchdog + autostart"]
    Y <-- "HTTP, 127.0.0.1" --> G
  end
  subgraph GO2["Unitree Go2 computer"]
    subgraph GC["one container: ons2-go2 (ROS 1 Noetic)"]
      M["ROS 1 master"]
      N["ONS2<br/>map planner · NeuPAN · mission manager"]
      B["command bridge<br/>(go to / follow / stop / reset)"]
      C["chassis bridge<br/>(optional)"]
      CP["cloud_publisher<br/>(optional, JSON for the cloud)"]
    end
    RB["ROS 1 to ROS 2 bridge<br/>(optional, own container)"]
    M -.- RB
    CP -.- RB
  end
  AW["Pulse runtime (ardia-robotics)<br/>AWS IoT · KVS"]
  RB -. "ROS 2" .-> AW
  FG["Foxglove<br/>(laptop)"]
  O1 & D & Y -- "Ethernet, ROS 1" --> M
  M --- N & B
  N -- "/cmd_vel" --> C
  FG -- "Wi-Fi, WebSocket" --> M
```

| Machine | Runs |
|---|---|
| **Jetson AGX Orin** | One container `odin-agx` with the Odin1 driver (the color camera needs USB 3), depth image, YOLO detector node, Florence-2 frame server and relay (separate processes inside it). The GPU services run in the container `odin-gpu` (see §GPU container): the detector (YOLOv5l, RF-DETR or YOLOE + tracker) always, Florence-2 there or on the host. On the host: watchdog and autostart services |
| **Go2 computer** | One container `ons2-go2` with the ROS 1 master, ONS2, command bridge, optional chassis bridge and Foxglove bridge (separate processes inside it; host ROS 2 untouched). Optional: `cloud_publisher` (`--with-cloud`, JSON for the cloud link, see `cloud/README.md`) and a second container `odin-bridge` (ROS 1 ↔ ROS 2) that carries it and the camera to the cloud side, or feeds the remote web monitor |
| **Laptop** | Foxglove layout with command panels and STOP / RESET buttons |

---

## 2. Changes inside the ONS2 tree

### 2.1 Upstream file modified (1)

| File | Change |
|---|---|
| `ros_ws/src/yolo_ros/scripts/yolo_detector.py` | **Color fix:** YOLOv5 expects RGB but received BGR (red and blue swapped), which hurt detection. **Confidence threshold** is now a parameter (`~conf_thres`, default 0.25) and can be changed live on `/yolo/set_conf`. |

### 2.2 New robot profile `robots/go2_agx/`

A copy of `robots/go2/` with:

| File | Change |
|---|---|
| `robot.yaml` | Odin1 on the AGX; chassis bridge disabled by default (enabled only on request, see §4). |
| `neupan/config.yaml` | **No reverse:** `output_gain` enabled with `v_bwd_gain: 0.0`. Forward and turning are unchanged; NeuPAN turns in place instead of backing up, because nothing watches behind the robot. |
| `neupan/planner.yaml` | **Slower for indoor use around people:** `ref_speed 0.4`, `max_speed [0.4, 0.6]` (upstream 0.625 / [0.625, 0.875]). Braking (`max_acce`) unchanged. |

### 2.3 New scripts and launch files

| File | Purpose |
|---|---|
| `scripts/ons2_go2_agx.sh` | ONS2 launcher for this setup. Same tmux windows, gates and mission manager as `ons2_go2.sh`, but the Odin1 is remote (its gates only check the data) and it reuses the existing ROS master. |
| `scripts/yolo_cmd_bridge.py` | Foxglove command interface: object list, go to, follow, multi-stop missions, Florence-2 objects, stop, reset (see §3). |
| `scripts/yolo_debug_compress.py` | Republishes the raw YOLO debug image as a small JPEG so Foxglove can show it over Wi-Fi. |
| `scripts/cloud_view.py` | Lightweight point clouds for Foxglove over Wi-Fi (downsampled live cloud and map cloud). |
| `scripts/go2_body_marker.py` | Draws the Go2 body and heading in Foxglove / RViz. |
| `ros_ws/src/ons2_bringup/launch/no_bridge.launch` | Empty chassis bridge: run the whole stack with nothing moving the legs. |
| `ros_ws/src/yolo_ros/launch/yolo_query_only.launch` | `yolo_detection.launch` without the detector (it runs on the AGX GPU). |

---

## 3. Commands from Foxglove

### `/yolo/command` (std_msgs/String) → answers on `/yolo/console`

| Command | Action |
|---|---|
| `list` | Numbered list of detected objects with distance and direction from the robot |
| `go 2` | Walk to object #2 and stop in front of it, facing it |
| `follow 1` | Follow object #1 (e.g. a person) using the mission manager's dynamic mode. With the GPU detector's tracker it follows that same object (its track), even with others of the class nearby; without a track, the nearest one of the class |
| `go F1` | Walk to object F1 found by Florence-2 |
| `find chair, fire extinguisher` · `find +backpack` · `find -chair` | What the open-vocabulary detector looks for (`DETECTOR=yoloe`, §5.1) |
| `track 2` · `track person` · `untrack` | The GPU detector's tracker follows object #2 of `list`, the most confident person, or nothing (§5.1) |
| `where the white suitcase` · `go to the white suitcase` | The semantic map's objects matching a text, by class and appearance; `go to` walks to the best one, also out of view (`agx/docs/SEMANTIC_MAP_OBJECT.md`) |
| `go F1 3 F2 wait 5` | One mission with several stops in that order, waiting at each |
| `stop` | Stop everything that moves the robot (follow, mission, NeuPAN, turns); keeps the lists |
| `reset` / `clear` | Stop, and also clear what could be reused later: the latched last route, object numbers, Florence objects and markers |
| `forget` | Forget the Florence-2 objects |

### `/florence/command` (std_msgs/String) → answers on `/florence/result`

| Command | Action |
|---|---|
| `chair`, `fire extinguisher`, … | Search any English word; results numbered and drawn on `/inspection/annotated/compressed` |
| `far chair` | Look farther with tiles of the image (~12 s) |
| `describe 2`, `check chair`, `show` | Describe / check / show results |
| `all` | Run the full checklist (`FLORENCE_CHECKLIST`) |
| `send on` · `send off` · `send 2 3` · `send all` | Pass Florence results to the command bridge as F1, F2 … (automatic by default) |
| `clean` | Remove all F objects and their markers |
| `track 2` · `untrack` | Make object #2 of the last search the target of the GPU detector's tracker (§5.1), or clear it |

Florence objects get their distance from the lidar depth image at the moment of the photo and are placed on the
map, so they can be used by `go F#`.

---

## 4. Safety

- **Chassis bridge is opt-in.** Without `--with-bridge` the stack publishes `/cmd_vel` but nothing moves the legs.
  With it, the upstream Go2 bridge **stands the robot up at start**: keep the remote control in hand.
- **No reverse and lower speed** in the NeuPAN profile (§2.2).
- **Follow uses fresh detections only**, placed on the map with the transform at the time of the photo; goals are
  sent only when the person is in front of the robot and beyond the stop distance, otherwise the robot stops and waits.
- **Manual takeover:** if the operator moves the robot with the remote while following, follow stops instead of
  pulling the robot back.
- **`stop` and `reset`** buttons in the Foxglove layout. `reset` also replaces the latched route, so a restarted
  planner cannot resume an old goal.
- **Follow log:** every follow decision and every non-zero `/cmd_vel` with its publisher is written to a log on
  the Go2, to diagnose unexpected motion.

---

## 5. Deployment files in `go2_agx/`

| Path | Contents |
|---|---|
| `go2/` | `start_odin_remote.sh` / `stop_odin_remote.sh` (create / remove the container `ons2-go2` with the ROS 1 master), `ons2_start.sh` / `ons2_stop.sh` (start / stop ONS2 inside it), `Dockerfile` (image `ons2:go2`), `start_bridge.sh` / `stop_bridge.sh` (optional ROS 1 ↔ ROS 2 bridge, container `odin-bridge`), `fastdds_udp.xml` (for the bridge), `remote_monitor_start.sh` (upstream web monitor on the Go2 host) |
| `agx/` | `agx_lib.sh` (helpers for the single container `odin-agx`, one process per component, and for the container `odin-gpu`), `start_odin_agx.sh` / `stop_odin_agx.sh` (creates the container, starts / stops the Odin1 driver), `start_depth_agx.sh`, `start_yolo_gpu_agx.sh` / `stop_yolo_gpu_agx.sh`, `start_semantic_map_embed_agx.sh` / `stop_semantic_map_embed_agx.sh` (dense semantic map), `setup_models.py` (downloads and prepares every model, with licenses), `start_perception_agx.sh` (Florence-2), `florence_service.py`, `florence_cmd_relay.py`, `cam_stream.py` (MJPEG camera view), `fix_odin_usb.sh`, `control_command_agx.yaml`, `odin_depth.launch`, `checklist.example.yaml` (for the Florence command `all`) |
| `agx/models/` | The GPU models (torch, container `odin-gpu`): `detectors.py` (YOLOv5, RF-DETR, YOLOE), `trackers.py` (IoU, BoT-SORT, SAM 2), `embedder.py` (OpenCLIP), `captioners.py` (none, Florence-2), `dense_encoder.py` (RayFronts encoder + voxel map of the embedding semantic map); `tests/` |
| `agx/services/` | One HTTP service per GPU feature (`odin-gpu`, run as `python -m services.<name>` from `~/odin_test`): `detector_service.py` (:8750, §5.1), `semantic_map_embed_service.py` (:8760, §5.2), on the shared `http_service.py` (route table, model thread); `tests/` |
| `agx/nodes/` | The ROS 1 nodes (Python 3.8, no torch): `detector_node.py` (upstream `yolo_detector` topics + tracks, `odin-agx`), `semantic_map_embed_node.py` (`odin-agx`), `semantic_map_object_node.py` (on the Go2, `ons2-go2`) |
| `agx/perception_core/` | The ROS-free, torch-free logic shared by the nodes and the services: `geometry.py` (Odin1 topics and frames, box → 3D from the lidar depth, camera → map, poses, depth reduction), `perception.py`, `object_store.py` (object map), `semantic_grid.py` (embedding map in the `/map` cells), `service.py` (client and ports of the GPU services), `debug_bev_image.py` (top view of the saved object map); tests in `tests/` (not deployed; all tests: `PYTHONPATH=go2_agx/agx:go2_agx/third_party/RayFronts python3 -m pytest go2_agx/agx`) |
| `agx/docs/` | `DETECTOR.md` (detector, trackers, embedder: the guide of §5.1), `SEMANTIC_MAP_OBJECT.md`, `SEMANTIC_MAP_EMBED.md` (§5.2) |
| `agx/yolo_gpu/` | `yolo5_stubs.py` (lets `yolo_trt/export_onnx.py` load the YOLOv5 code without its training extras) |
| `agx/yolo_trt/` | `get_weights.sh` (YOLOv5 weights), `export_onnx.py` (YOLOv5l → ONNX), `build_engine.sh` (TensorRT FP16 engine) |
| `detector.env.example` | Detector / tracker selection, copied to `~/.config/go2_agx/detector.env` |
| `agx/system/` | `odin_watchdog.sh`, `odin_autostart.sh`, `odin_usb_tuning.sh`, their systemd units and the udev rule |
| `agx/docker/` | `Dockerfile.driver` (image `odin-drv:0144`, build base), `Dockerfile.yolo` (image `odin-yolo:0144`, the image the container `odin-agx` runs), `Dockerfile.gpu` (image `odin-gpu:go2`, the container for the GPU model services) |
| `cloud/` | Our side of the link to AWS: `cloud_publisher.py` (JSON of pose, map, mission, YOLO, Florence-2), schemas, examples, tests, `verify_topics.py`; started with `ons2_start.sh --with-cloud`. See `cloud/README.md` |
| `ros2/` | The ROS 2 port (`ros2_ws/src/go2_agx_ros2`, `go2_leg_bridge`, the Odin1 ROS 2 driver image), not yet the real Go2's stack. See [`ros2/README.md`](ros2/README.md) |
| `build_images.sh`, `push_images.sh`, `pull_images.sh` | build the 5 images from the repo; publish the three that run the stack to AWS ECR (dry run by default) / pull them on another Go2 |
| `install.sh`, `test_stack.sh`, `walk_monitor.py` | host set-up; start and check everything (`CLOUD=1` adds the cloud link); the walking test of one goal (moves the robot with the chassis bridge on) |
| `foxglove/` | Layout with 3D view, camera / YOLO / Florence images, command panels and STOP / RESET buttons |
| `third_party/RayFronts` | Git submodule: [RayFronts](https://github.com/RayFronts/RayFronts) (MIT), the library of the dense semantic map (`agx/docs/SEMANTIC_MAP_EMBED.md`); copied to `~/odin_test/RayFronts` by `install.sh` |
| `patches/` | `odin-perception-annotation-boxes.patch` (separate `Odin-perception` repository: boxes were never drawn on the annotated image) and `odin_ros_driver-optional-no-raw-rgb.patch` (optional switch to publish only the compressed image) |

**One container (AGX):** all ROS 1 parts run in `odin-agx` as processes named `driver`, `cam`, `depth`, `yolo`,
`capture` and `relay`. Each has a pid file and a "wanted" mark in `/run/odin/` and a log in `~/odin_test/logs/agx/`.
Restarting the driver keeps the container and the other processes. The GPU model services (detector,
Florence-2) are not in this container: it is ROS Noetic (Python 3.8) and the JetPack 6 GPU wheels are Python 3.10. They run
in the container `odin-gpu` (Florence-2 also on the host when the image does not exist; see §GPU container).

**Watchdog (AGX):** restarts the Odin1 driver if odometry stops (cancelling any mission first and resetting the USB
hub if needed), and relaunches the depth, YOLO and Florence processes if they crash or lose the ROS master.
**Autostart (AGX):** at boot, waits for the Odin1, the Ethernet link and the ROS master, then starts everything in
order with retries.

**YOLO on TensorRT (AGX):** the default detector is YOLOv5l from a TensorRT FP16 engine. Measured on the AGX in the 30 W power mode, with
Florence-2 sharing the GPU: about 45–50 ms per image instead of 300–430 ms, so the detector keeps up with the camera
(~10 Hz, ~0.15 s latency, before ~4 Hz and ~0.3 s), with the same detections (47 of 47 on the test images, confidence
within ±0.01).

### 5.1 GPU detector: selectable detector + tracker

**Guide (the single reference for models, launch, topics and speed): [`agx/docs/DETECTOR.md`](agx/docs/DETECTOR.md).**

`start_yolo_gpu_agx.sh` starts the detector service (process `yolosvc` in `odin-gpu`, `127.0.0.1:8750`) and its ROS node
(process `yolo` in `odin-agx`, node `/yolo_detector`). `DETECTOR`, `TRACKER` and `CAPTIONER` in
`~/.config/go2_agx/detector.env` choose the models. It publishes `/perception/*` (tracks, 3D, masks, appearance) and the upstream `/yolo_*` topics, so
`object_query_node`, `yolo_cmd_bridge.py`, `cloud_publisher` and the Foxglove layout keep working. The logic without ROS
is in `agx/perception_core/`, shared with the semantic map (`agx/docs/SEMANTIC_MAP_OBJECT.md`). Our code is ROS 1 only for now;
dev's ROS 2 `yolo_detector` (`ros2/README.md`) still works with this service through its older `/names` + `/infer`
(detections only).

```bash
cp go2_agx/detector.env.example ~/.config/go2_agx/detector.env      # once; then pick DETECTOR / TRACKER in it
~/odin_test/start_yolo_gpu_agx.sh                                    # or: --detector yoloe --tracker sam2
GO2_SSH=local ./go2_agx/test_stack.sh all                            # full check on the Go2
```

### 5.2 Semantic maps

`SEMANTIC_MAP` in `~/.config/go2_agx/network.env` (same value on both machines) picks them: `object` (the objects the
detector sees, in the map frame, with appearance and text queries: `agx/docs/SEMANTIC_MAP_OBJECT.md`, started by
`ons2_start.sh` on the Go2), `embedding` (a dense language-aligned map of all views in the `/map` cells, RayFronts:
`agx/docs/SEMANTIC_MAP_EMBED.md`, started by the AGX autostart or `start_semantic_map_embed_agx.sh`), `object+embedding`
or `none`. Both follow one pattern: topics `/map/semantic/<object|embed>/{query,query/result,command}` (`save` |
`clear`), one save folder per run (written on `save` and at shutdown), and for the embedding map a GPU service + a ROS
node started by one script, as the detector.
All models of the detector, trackers, embeddings, Florence-2 and the dense map are prepared once by
`agx/setup_models.py` (licenses and links in its header; the dense map's RADIO v2.5-B is non-commercial).

---

## 6. Installation

The scripts expect these locations (they can be changed inside the scripts).

**Go2 computer, quick path** (on the Go2, from a clone of this repository; no sudo):
```bash
./go2_agx/install.sh --check      # host check: JetPack 6, docker + nvidia runtime, disk, internet, Odin1, images, map
./go2_agx/build_images.sh         # the images (about 40 GB, long)
./go2_agx/install.sh --ons2 --engine   # submodules, scripts, network.env, detector.env, YOLO folders + weights, ~/ons2 build, TensorRT engine
```
`install.sh` copies the scripts to `~/odin_test`, `~/ons2_docker` and `~/odin_nav_stack/drv0144`, creates `network.env` and
`control_command_agx.yaml` if missing (never overwrites them), downloads the official YOLOv5l weights (`agx/yolo_trt/get_weights.sh`, checked by
sha256) and can build the TensorRT engine inside `odin-gpu` (`agx/yolo_trt/build_engine.sh`, no TensorRT on the host). You still copy the map file
yourself, and the optional watchdog needs sudo. On 27 Nov 2026 all of it was run on the Go2 from a fresh clone: `install.sh --check` (13 of 13 ok), `install.sh`, `--ons2` (workspace built) and
`--engine` (engine built, 95.6 MB). The manual steps below are what it does.

**Go2 computer**
1. This repository at `~/ons2`, built inside the container as upstream describes.
2. `go2_agx/go2/ons2_*.sh`, `remote_monitor_start.sh` and `Dockerfile` in `~/ons2_docker/`;
   `start_odin_remote.sh`, `stop_odin_remote.sh`, `start_bridge.sh`, `stop_bridge.sh` and `fastdds_udp.xml` in
   `~/odin_nav_stack/drv0144/`.
3. Images: `./go2_agx/build_images.sh` builds all four in order: `odin-nav:drv0144` (`docker/Dockerfile.global` on
   `dustynv/ros:noetic-pytorch-l4t-r35.3.1`), `ons2:go2`, `odin-drv:0144` + `odin-yolo:0144`, `odin-gpu:go2`. It needs about 40 GB
   free and skips images that exist; `BASE_TAG=odin-nav:drv0144-rebuilt` builds a test copy. The base recipe was read from `docker history`
   of the working image. On 27 Nov 2026 the base and `ons2:go2` were rebuilt from the repo on the Go2 and `test_stack.sh all` and
   `verify --resilience` passed on them (run on the Go2 with `GO2_SSH=local`). Known differences from the older image: `scs` 3.3.2 (was
   3.2.11), no `netifaces`; driving with the chassis was not compared yet. `odin-drv`, `odin-yolo` and `odin-gpu` were not rebuilt in that test. `ros1_bridge:go2` (optional bridge) is still from ONS1.

**Jetson AGX Orin**
1. `go2_agx/agx/*` in `~/odin_test/`; the `yolov5` submodule copied to `~/odin_test/yolo_gpu/yolov5`.
2. Images `odin-drv:0144` and then `odin-yolo:0144` (see `agx/docker/`); the container runs the second.
3. [Odin-perception](https://github.com/ManifoldTechLtd/Odin-perception) in `~/odin-perception` with its CUDA
   virtual environment and the Florence-2 model, plus `patches/odin-perception-annotation-boxes.patch`.
4. YOLOv5l weights (path in `YOLO_WEIGHTS`) and your relocalization map as
   `~/odin_test/maps/relocalization/map.bin`.
5. A static address (`AGX_IP`) on the Ethernet port to the Go2 (NetworkManager profile `go2-net`) and the network file (§8).
6. Optional services: `agx/system/*.sh` in `/usr/local/bin/`, `*.service` in `/etc/systemd/system/`, the udev rule
   in `/etc/udev/rules.d/`, then `systemctl enable odin-usb-tuning odin-watchdog odin-autostart`.
7. Optional Florence-2 checklist: `agx/checklist.example.yaml` as `~/perception_test/checklist.yaml`.
8. TensorRT engine (required for the default `DETECTOR=yolov5`; about 15 minutes of GPU, with the robot idle), in `~/odin_test/yolo_trt`:
   ```bash
   ~/odin-perception/.venv/bin/python export_onnx.py
   /usr/src/tensorrt/bin/trtexec --onnx=yolov5l.onnx --saveEngine=yolov5l_fp16.engine --fp16 \
     --minShapes=images:1x3x256x256 --optShapes=images:1x3x544x640 --maxShapes=images:1x3x640x640 \
     --memPoolSize=workspace:2048
   ```
   (or `yolo_trt/build_engine.sh`, which does both inside `odin-gpu`). Rebuild the engine after a JetPack / TensorRT
   update. Other detectors and trackers: §5.1.

**Both machines**
- Keep the clocks of the Go2 and the AGX synchronized (NTP, e.g. systemd-timesyncd with a short poll interval):
  ROS combines time stamps from both machines, and an offset moves objects to the wrong place on the map.
- AGX Ethernet profile to the Go2, for example:
  `nmcli con add type ethernet ifname eno1 con-name go2-net ipv4.method manual ipv4.addresses <AGX_IP>/24 ipv4.never-default yes`

**Publishing the images to AWS ECR, and using them on another Go2** (`push_images.sh`, `pull_images.sh`)

The three images that run the stack (`ons2:go2`, `odin-yolo:0144`, `odin-gpu:go2`) are `arm64`. A repository may hold several images, so there are two layouts: **one private repository each** (default: `<PREFIX>/odin_ons2`, `odin_yolo`, `odin_gpu`, prefix `robotics`, tag = the version), or **all three in one existing repository** with `REPO=<name>` (tags `ons2-<VERSION>`, `yolo-<VERSION>`, `gpu-<VERSION>`). They are large: about 7.2, 1.2 and 6.9 GB compressed (what `docker image inspect` reports, and what is uploaded, about 15 GB in all; `docker images` shows the unpacked 24, 6 and 19 GB), so run the push on the Go2 itself.

1. Create the repository (or the three) once, private, ideally with **tag immutability on** and scan on push on, in the console or with `--create-repos` (which creates them that way). In a repository that allows overwriting tags, the script still refuses to push a tag that already exists.
2. Log in to AWS yourself (`aws sso login`, or export keys in the shell; nothing is read from or written to a file by the scripts).
3. On the machine with the images:
   ```
   export REGISTRY=<account>.dkr.ecr.<region>.amazonaws.com VERSION=1.0.0
   ./go2_agx/push_images.sh                    # dry run: checks the images, prints what it would push, pushes nothing
   ./go2_agx/push_images.sh --push             # logs in to ECR and pushes (add --create-repos if the repositories do not exist)
   ```
   It refuses `VERSION=latest` and a version that already exists in ECR, and prints the digest of each pushed image.
4. On a new Go2 (instead of `build_images.sh`):
   ```
   ./go2_agx/pull_images.sh                    # pulls the three and retags them to the local names; --force replaces existing ones
   ./go2_agx/install.sh --check && ./go2_agx/install.sh --ons2 --engine
   ```

Not in the images, so still needed on a new Go2: the ONS2 workspace in `~/ons2` (`install.sh --ons2`), the scripts, YOLO weights and engine, the maps and the configs. `ros1_bridge:go2` (cloud link) has no Dockerfile in this repo and is not covered by these scripts. YOLOv5 code (AGPL) is inside the images: fine for a private registry, check before sharing outside the company. The scripts were checked only as a dry run against a stand-in `docker`; the first real push has not been done.

---

## 7. Start-up order

1. **Go2:** start the container `ons2-go2` with the ROS master: `~/odin_nav_stack/drv0144/start_odin_remote.sh`
   (add `--with-bridge` only if you use the remote web monitor).
2. **AGX:** power it on. The autostart service brings up the Odin1 driver (relocalization), depth, YOLO and
   Florence-2 in about 1–2 minutes (by hand: `start_odin_agx.sh go2`, `start_depth_agx.sh`,
   `start_yolo_gpu_agx.sh`, `start_perception_agx.sh`).
3. **Go2:** start ONS2: `~/ons2_docker/ons2_start.sh --map=<map_name> --with-yolo-agx`, adding `--with-bridge` only
   when the robot should walk. The semantic maps follow `SEMANTIC_MAP` in
   `network.env`: `object` keeps the detected objects in the map frame (`agx/docs/SEMANTIC_MAP_OBJECT.md`; Foxglove / RViz:
   `/map/semantic/object/markers` on `/map`), `embedding` the dense map of all views (`agx/docs/SEMANTIC_MAP_EMBED.md`;
   `/map/semantic/embed/relevancy`), `object+embedding` both, `none`. Add `--with-cloud` to also run `cloud_publisher` (JSON for the cloud link, see `cloud/README.md`;
   it also starts the ROS 1 → ROS 2 bridge `odin-bridge` if needed). The cloud side itself is the Pulse profile in ardia-robotics.
4. **Laptop:** open Foxglove, connect to `ws://<GO2_WIFI_IP>:8765` and import the layout from `foxglove/`.

Stop with `ons2_stop.sh` on the Go2 (only ONS2; the container and the master keep running), `stop_odin_agx.sh all` on the AGX
(it also removes `odin-gpu`; without `all` it stops only the driver) and `stop_odin_remote.sh` on the Go2 (master and container).

### AGX container `odin-agx`

All ROS 1 parts of the AGX run in this one container (see §5). `start_odin_agx.sh` creates it; the other start scripts
add processes to it and need the driver running first. Nothing needs to be started inside by hand.

| Process | Started by | Log (host, `~/odin_test/logs/agx/`) |
|---|---|---|
| `driver`, `cam` | `start_odin_agx.sh go2` | `driver.log`, `cam.log` |
| `depth` | `start_depth_agx.sh` | `depth.log` |
| `yolo` | `start_yolo_gpu_agx.sh` | `yolo.log` (the detector service logs to `~/odin_test/logs/gpu/yolosvc.log`) |
| `capture`, `relay` | `start_perception_agx.sh` | `capture.log`, `relay.log` |
| `embed` | `start_semantic_map_embed_agx.sh` (the autostart, with `SEMANTIC_MAP` embedding) | `embed.log` (the service: `~/odin_test/logs/gpu/embedsvc.log`) |

```bash
docker exec odin-agx ls /run/odin                 # processes started (NAME.pid) and wanted (NAME.on)
docker exec odin-agx bash -c "source /opt/ros/noetic/setup.bash; rosnode list"   # ROS nodes
tail -f ~/odin_test/logs/agx/driver.log           # follow one component
~/odin_test/stop_odin_agx.sh depth                # stop the driver + camera + depth (also: perception, all)
~/odin_test/stop_yolo_gpu_agx.sh                  # stop the detector node and its GPU service
```

- **Restarting the driver** (by hand or by the watchdog) keeps the container and the other processes.
  Re-running a start script restarts only its own process. The watchdog relaunches a process that died, but not one
  you stopped on purpose.
- **Changed `control_command_agx.yaml`, the relocalization map or the mounts:** these are fixed when the container is
  created. Apply them with `stop_odin_agx.sh all` and then start again. The same happens by itself if the ROS master
  address changes.
- **Moving from the old setup** (five containers `odin-agx`, `odin-depth`, `odin-yolo-gpu`, `odin-perception-cap`,
  `odin-perception-cmd`): the first `start_odin_agx.sh` removes them and creates the single container. Copy
  `agx/*` (including `agx_lib.sh`) to `~/odin_test/`, `agx/system/*.sh` to `/usr/local/bin/`, and run
  `sudo systemctl restart odin-watchdog`.
- **GPU services are not in `odin-agx`** (Python 3.10 wheels): the detector service runs in `odin-gpu`, Florence-2 there
  or on the host, so `docker logs` is no longer where to look; use the log files: `~/odin_test/logs/gpu/yolosvc.log` and
  `florence.log` (Florence-2 on the host: `~/perception_test/florence_service.log`).

### Everything on the Go2 Jetson (no AGX)

The same two containers can run on the Go2 itself: `ons2-go2` (ROS master + ONS2) and `odin-agx` (Odin1 driver, camera
stream, depth). Only the Go2 needs `network.env`, and `AGX_IP` can stay empty.

1. Copy `go2_agx/agx/*` to `~/odin_test/` on the Go2, link the maps (`ln -s ~/odin_nav_stack/docker/maps ~/odin_test/maps`) and
   load the image `odin-yolo:0144` (`docker save` on the AGX, `docker load` on the Go2).
2. `start_odin_remote.sh`, then `~/odin_test/start_odin_agx.sh same` (the mode `same` joins the master of `ons2-go2` on this
   machine; no cable wait), then `start_depth_agx.sh`, then `ons2_start.sh --map=<map_name> --with-yolo`.
3. YOLO runs on the CPU (ONS2's own YOLOv5s, about 1-4 Hz) and there is no Florence-2, unless the GPU environment of the AGX is
   installed on the Go2 too (the image `odin-gpu:go2`, the detector's model files and the YOLOv5l TensorRT engine, see
   §GPU container); then use `start_yolo_gpu_agx.sh`, `start_perception_agx.sh` and `--with-yolo-agx` as in §7.
   Measured on the Go2 (Orin NX, JetPack 6.2): the YOLO debug image runs at about 10 Hz with the GPU path and 1-4 Hz on the CPU.

The watchdog and autostart detect this mode by themselves (the master address belongs to this machine) and skip the GPU
parts when `~/odin-perception/.venv` does not exist.

### GPU container `odin-gpu` (optional third container)

Runs the two GPU model services, as the processes `yolosvc` (the detector service, §5.1, port 8750) and `florence` (Florence-2, port 8740),
instead of running them on the host. The ROS side stays in `odin-agx` (`yolo`, `capture`, `relay`). Host network, so the addresses
`127.0.0.1:8750` / `:8740` do not change.

- **Image:** `odin-gpu:go2`, from `agx/docker/Dockerfile.gpu` (NVIDIA JetPack 6.1 image: CUDA 12.6, cuDNN 9, TensorRT 10.3, Python 3.10). It also
  holds the whole Odin-perception setup: cuSPARSELt, a virtualenv with torch 2.8 (Jetson wheel) and the packages pinned in
  `agx/docker/perception-requirements.txt`, the Odin-perception code at a pinned commit with `patches/odin-perception-annotation-boxes.patch`,
  and the Florence-2 model at a pinned revision (downloaded while building; later runs need no internet). Label `odin.perception=baked`.
  It also has the detector service's packages: BoxMOT (BoT-SORT), SAM 2, Ultralytics (YOLOE) and OpenCLIP.
  Build once from the repository root (internet needed): `docker build -f go2_agx/agx/docker/Dockerfile.gpu -t odin-gpu:go2 .`
  (`odin-yolo:0144` has the same Odin-perception code baked in for the frame server).
- **Needs on the host:** the Docker `nvidia` runtime (it mounts only the GPU driver; CUDA, cuDNN, TensorRT and Odin-perception come from the
  images), a JetPack 6.x host, and `~/odin_test` (service code, detector weights and TensorRT engines, mounted at the same path). An older
  image without the label still gets `~/odin-perception` mounted from the host, as before.
- **Selection:** `start_yolo_gpu_agx.sh` always uses the container (created on first use). `start_perception_agx.sh` uses it when the image exists
  and the host otherwise (Florence-2 only: force one with `GPU_MODE=container` or `GPU_MODE=host`). A copy of a service left on the host is stopped first (it would hold the port).
- **Stop:** `stop_yolo_gpu_agx.sh` stops the detector service (the container stays); `stop_odin_agx.sh all` removes the container.
- **TensorRT engine:** it only loads with the TensorRT version that built it. On the Go2 the image has TensorRT 10.3.0, the same as the host
  (JetPack 6.2), and it loaded the engine built on the host; with another version, rebuild the engine (§ Jetson AGX Orin, step 8).
- **Tested on the Go2** (26 Nov 2026): PyTorch sees the GPU inside the container, `test_stack.sh verify` expects the three containers and
  checks `yolosvc` and `florence`, and a Florence-2 search followed by `go F1` walked the robot to the object.

### Test script

`go2_agx/test_stack.sh` starts and checks everything from a PC with SSH access (`STACK=single` for everything on the Go2,
`STACK=two` for AGX + Go2): `check`, `deploy`, `start`, `verify [--resilience]`, `stop`, `all`. It never starts the chassis
bridge (so with the bridge running by hand, its safety check fails on purpose). With the image `odin-gpu:go2` on the machine and the GPU path it expects three
containers (`odin-agx`, `ons2-go2`, `odin-gpu`) and checks their processes; `GPU_MODE=host` forces the host mode (Florence-2 only; the detector always uses `odin-gpu`). SSH targets and passwords come from the environment (`GO2_SSH`, `GO2_SSHPASS`, ...); see the header of the script. `GO2_SSH=local` runs the whole test on the Go2 itself (no SSH, no password). `CLOUD=1` also starts `cloud_publisher` (`--with-cloud`) and verifies its messages (envelope, identity, `odin.pose.v1`, `odin.status.v1`); see `cloud/README.md`.

### Full test of the stack, with AWS and walking (what was run on 27 Nov 2026)

On the Go2, from `~/demo-go2/Odin-Nav-Stack2` (the cloud side is in ardia-robotics, see `cloud/README.md`):

1. **Automated: start and check, legs still.** `CLOUD=1 GO2_SSH=local ./go2_agx/test_stack.sh all` runs the preflight (12 checks, including the cloud files and the bridge image), starts everything in order with the `cloud` window, and verifies it. Result: **42 passed, 0 failed** (containers, driver and AI processes, YOLO and Florence-2 services, ROS nodes, relocalization, depth, camera, `list`, the `cloud_publisher` messages).
2. **YOLO and Florence-2 by hand.** Publish `list` on `/yolo/command` (answers on `/yolo/console`): `chair 0.79, 2.27 m ahead`. Publish `chair` on `/florence/command`: `F1 chair 1, 2.31 m, map (0.53, 1.69)`, and `list` shows `F1`. Note: `/florence/result` is latched, so reading it right after sending can show the old greeting; `/yolo/console` shows the new `Florence-2 sent 1 'chair'` line.
3. **AWS** (`cloud/README.md`): `scripts/go2_odin/preflight_aws.sh`, `start.sh --aws --stream`, `check.sh`, the MQTT test client and the KVS viewer.
4. **Navigation, legs still.** Without `--with-bridge`, `go F1` starts a mission: the status shows `NAVIGATING` with the goal and distance (1.87 m, constant: the robot does not move), and `rosservice call /waypoint_manager/cancel` ends it (`CANCELLED`).
5. **Walking** (remote in hand, clear floor): `ons2_stop.sh`, then `ons2_start.sh --map=restaurant_walls --with-yolo-agx --with-cloud --with-bridge` (the robot stands up by itself). The restart clears the saved objects, so search `chair` again, then run `walk_monitor.py` (it sends `go F1`, prints the mission every 2 s and stops the robot on a stall):
   ```
   docker exec ons2-go2 bash -c "source /opt/ros/noetic/setup.bash; source ~/ons2/ros_ws/devel/setup.bash; python3 ~/ons2/go2_agx/walk_monitor.py 100"
   ```
   Result on 27 Nov: from 1.85 m, the robot walked 1.52 m in about 6 s, turned to face the chair (`ALIGNING`) and the mission ended `COMPLETED`, about 0.6 to 0.7 m from the chair. No stall in this run (the earlier `go 2` run stalled at 1.3 m). After the mission ended, the position changed by up to about 0.3 m over 30 s with the walking command at zero; not explained yet.
6. **Stop:** `ons2_stop.sh` (the robot sits down), `scripts/go2_odin/stop.sh`, `stop_yolo_gpu_agx.sh`, `stop_odin_agx.sh all`, `stop_odin_remote.sh`, `stop_bridge.sh`.

### Go2 container `ons2-go2`

One container (image `ons2:go2`) holds the ROS 1 master and ONS2. `start_odin_remote.sh` creates it and starts the master
as the process `master`; `ons2_start.sh` then starts ONS2 inside it (tmux session `ons2_go2`). The AGX connects to the
master at `GO2_IP:11311`.

```bash
docker exec -it ons2-go2 tmux attach -t ons2_go2      # ONS2 windows (Ctrl+b d to leave)
tail -f ~/ons2/logs/master.log                        # the ROS master
~/ons2_docker/ons2_stop.sh                            # stop only ONS2 (master and AGX connection stay)
~/odin_nav_stack/drv0144/stop_odin_remote.sh          # stop master + container (the AGX loses its master)
```

- **Restarting ONS2** (`ons2_start.sh` again, `--with-bridge`, `--with-yolo-agx`...) does not touch the master, so the AGX
  stays connected. Re-running `start_odin_remote.sh` while everything runs does nothing.
- **Stopping the master** (`stop_odin_remote.sh`) stops ONS2 too. The AGX processes then register again in the new
  master; the AGX watchdog relaunches them.
- **Optional ROS 1 ↔ ROS 2 bridge** (only for `remote_monitor_start.sh`): `start_bridge.sh` / `stop_bridge.sh`, or
  `start_odin_remote.sh --with-bridge`. It is a separate container (`odin-bridge`, image `ros1_bridge:go2`, ROS Foxy) and
  is not needed for navigation.
- **Moving from the old setup** (containers `odin-master`, `odin-bridge`, `ons2-go2`): the first `start_odin_remote.sh`
  removes `odin-master` and the old `ons2-go2` and creates the new one. Copy the `go2/` scripts to the two folders of §6.

---

## 8. Configuration

**Network (required).** Copy `go2_agx/network.env.example` to `~/.config/go2_agx/network.env` on both the Go2
computer and the AGX, with the same values. The scripts stop with a message while a value is missing.

| Variable | Meaning |
|---|---|
| `GO2_IP` | Address of the Go2 computer on its internal wired network; it runs the ROS master |
| `AGX_IP` | Static address given to the AGX on the Ethernet cable to the Go2 |

**Other settings** are environment variables with defaults:

| Variable | Default | Meaning |
|---|---|---|
| `ODIN_USER` | user with UID 1000 | AGX user that owns `~/odin_test` (watchdog / autostart run as root) |
| `DETECTOR`, `TRACKER`, `CAPTIONER` | `yolov5`, `none`, `none` (the example file: `florence`) | GPU detector selection, in `~/.config/go2_agx/detector.env` (§5.1) |
| `SEMANTIC_MAP_DIR` | unset (the example `network.env` has `~/ons2/semantic_maps`) | Go2, in `network.env`: where the semantic map saves itself; unset = not saved (`agx/docs/SEMANTIC_MAP_OBJECT.md`) |
| `YOLO_WEIGHTS` | `~/odin_test/yolo/ros_ws/src/yolo_ros/scripts/models/yolov5l.pt` | YOLOv5 PyTorch weights that `yolo_trt/export_onnx.py` turns into the engine |
| `FLORENCE_CHECKLIST` | `~/perception_test/checklist.yaml` | List used by the Florence command `all` |
| `ONS2_MAP_PCD` | `~/ons2/ros_ws/src/map_planner/maps/map.pcd` | Point cloud shown by `cloud_view.py` |
| `GO2_LOG_DIR` | `~/ons2/logs` | Logs, including the follow log |

---

## 9. Not included in this repository

- **Model weights** (YOLOv5, RF-DETR, YOLOE, OSNet, SAM 2, OpenCLIP, Florence-2): from their official sources. They come
  with the robot's setup (list of files: `agx/docs/DETECTOR.md`); TensorRT engines are built on the device and are
  specific to its TensorRT version (only YOLOv5's has a build script here).
- **Maps and missions** (point clouds, occupancy grids, relocalization maps, waypoint files): they are specific to
  each site; create your own with the upstream map tutorial.
- **Logs** generated at run time.
- **Local backup copies** and earlier experiments not used by this setup.
- **Site network details and credentials.**
- **The cloud side** (cloud and media gateways, AWS IoT / KVS, their credentials): the Pulse profile in ardia-robotics,
  branch `go2-demo`. This repo only publishes the ROS topics it reads (`cloud/README.md`).

---

## 10. Known limitations

- The Odin1 USB 3 link is sensitive to cable quality and strain; the watchdog recovers from drops but a short,
  well-secured cable is required.
- The detector keeps up with the camera (~10 Hz) with YOLOv5 on TensorRT (measured); YOLOE + a tracker is estimated to as well (`agx/docs/DETECTOR.md` §6).
  Detection of small or partially hidden objects from the robot's low viewpoint is limited.
- Florence-2 *base* finds and describes objects but does not answer free-form questions.
- `go N` stalled once (27 Nov, `go 2`: NeuPAN kept sending about 0.1 m/s with no movement and the mission gave up 1.3 m from the chair; cause not found). A later `go F1` on the same images completed. One success is not a fix.

---

## 11. Credits and license

Built on [Odin Navigation Stack 2](https://github.com/ManifoldTechLtd/Odin-Nav-Stack2) by Manifold Tech.

- The additions in this branch are distributed under the **GNU GPL v3.0**, like ONS2 (see `LICENSE`).
- Files copied from Apache-2.0 sources keep their original copyright and license header (or, where the original
  has none, a note of where they come from) and say what was modified: `ros_ws/src/yolo_ros/scripts/yolo_detector.py`, `ros_ws/src/yolo_ros/launch/yolo_query_only.launch`,
  `robots/go2_agx/neupan/*.yaml`, `go2_agx/agx/control_command_agx.yaml`
  and `go2_agx/agx/odin_depth.launch`.

Third-party components, used but not included here (each keeps its own license):

| Component | License | How it is used |
|---|---|---|
| [YOLOv5](https://github.com/ultralytics/yolov5) | AGPL-3.0 | upstream submodule; its YOLOv5l weights become the detector's TensorRT engine |
| [RF-DETR](https://github.com/roboflow/rf-detr) | Apache-2.0 | detector (`DETECTOR=rfdetr`) |
| [BoxMOT](https://github.com/mikel-brostrom/boxmot) (BoT-SORT, OSNet) | AGPL-3.0 | trackers, in the `odin-gpu` image |
| [Ultralytics](https://github.com/ultralytics/ultralytics) (YOLOE) | AGPL-3.0 | detector (`DETECTOR=yoloe`), in the `odin-gpu` image |
| [SAM 2](https://github.com/facebookresearch/sam2) | Apache-2.0 | tracker (`TRACKER=sam2`), in the `odin-gpu` image |
| [OpenCLIP](https://github.com/mlfoundations/open_clip) (ViT-B/32, LAION-2B weights) | MIT | object appearance embeddings for the semantic map queries, in the `odin-gpu` image |
| [NeuPAN](https://github.com/hanruihua/NeuPAN) | GPL-3.0 | part of ONS2 |
| [odin_ros_driver](https://github.com/manifoldsdk/odin_ros_driver) | Apache-2.0 | upstream submodule; built in `Dockerfile.driver` |
| [Odin-perception](https://github.com/ManifoldTechLtd/Odin-perception) | Apache-2.0 (see its `NOTICE`) | installed separately; `patches/` holds a small fix for it |
| [Florence-2](https://huggingface.co/microsoft/Florence-2-base-ft) | MIT | model weights, downloaded separately |
| [Unitree SDK2](https://github.com/unitreerobotics/unitree_sdk2) | BSD-3-Clause | downloaded when building `go2/Dockerfile` |
| [TensorRT](https://developer.nvidia.com/tensorrt) | NVIDIA proprietary, part of JetPack | used through the JetPack installation; not included |
