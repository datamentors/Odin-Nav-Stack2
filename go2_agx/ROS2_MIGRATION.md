# Go2 + Odin1: moving the robot stack to ROS 2

Branch `feat/go2-agx-ros2`, based on `dev` at `046ba22`. The starting point is the Go2 + Odin1 stack
as described in Toni's stack guide of 27 Nov 2026 (`go2_agx/README.md`, `go2_agx/cloud/README.md`).
That stack passed `test_stack.sh all` 42/42 and the `go F1` walk. The guide calls the ECR scripts and
`walk_monitor.py` "not pushed yet"; they are in `dev` now (`23210ea`..`046ba22`).

Decision (owner, 28 Nov 2026): move everything to ROS 2, our own code included, unless something cannot be moved.

## Why the OS does not change

- **The Odin1 itself:** a USB device with Manifold firmware. There is no ROS on it.
- **The ROS version:** set by the driver on the Jetson. Manifold's `odin_ros_driver` supports ROS 2
  Humble on Ubuntu 22.04, and the fork already has it at `ros2_ws/src/odin_ros_driver`.
- **The Jetson:** runs JetPack 6 (L4T r36.4), which is Ubuntu 22.04, the base for Humble. ROS 1 is
  there only because we built the images on `ros:noetic-ros-base`.
- **Target:** ROS 2 Humble on the robot. The cloud sim (dm-voice_robot_demo `docs/GO2_SIM.md`) runs
  Jazzy, so all our code must build and pass its tests on both distros.

## Component map (from the stack guide)

| Today (ROS 1) | Where | ROS 2 target | Status |
|---|---|---|---|
| ROS master `start_odin_remote.sh` (roscore :11311) | `go2_agx/go2/` | none: DDS discovery. One `ROS_DOMAIN_ID` and `fastdds_udp.xml` shared with Pulse | to do |
| Odin1 driver (`odin-agx`, `Dockerfile.driver` on Noetic) | `go2_agx/agx/docker/` | `ros2_ws/src/odin_ros_driver` (Manifold, Humble) in a Humble image on L4T | to do: build on the Orin, check the topics match the recon fixtures |
| `cam` stream :8080, `depth` (`odin_depth.launch`) | `go2_agx/agx/` | ROS 2 node + launch; same topic names (`/odin1/depth_img_competetion` kept, typo included) | to do |
| Frame server `capture` :8730 (Odin-perception `ros1_odin_node`) | Odin-perception + patch | Odin-perception's own ROS 2 adapter `inspection_perception.adapters.ros2_capture` (same HTTP contract; no `--serve` flag; use `--long-side 0`). `go2_agx_ros2` launch `frame_server:=true` | works in Docker on Jazzy and Humble (stub image, 28 Nov): `/meta.json`, `/latest.jpg` with `X-Frame-Stamp-Ns` = a `/yolo_detections` stamp. The annotation patch (`go2_agx/patches/odin-perception-annotation-boxes.patch`) is not applied there yet |
| YOLO node (`yolo_detector_gpu.py`) | `go2_agx/agx/yolo_gpu/` | `go2_agx_ros2/yolo_detector.py` | ported; Docker test passed on Jazzy and Humble (28 Nov, stubs): 3D person from synthetic image+depth, 2D+3D same stamp, ignore list. Not on the robot or in Isaac yet |
| `yolo_cmd_bridge.py` (`list`/`go`/`follow`) | `scripts/` | `go2_agx_ros2/yolo_cmd_bridge.py` | ported; Docker test passed on Jazzy and Humble: `list` text = ROS 1 (supervisor regex), `go 1` -> `/map_planner/plan` + goal, `follow 1`, `stop`. THEIR object_query_node console is gone (separator line kept) |
| Florence `relay` | `go2_agx/agx/florence_cmd_relay.py` | `go2_agx_ros2/florence_relay.py` | ported; Docker test passed on Jazzy and Humble (fake :8740): result text, `/florence/objects_3d`, F1 in `list` |
| `cloud_publisher` (`/cloud_gateway/*`, `odin.*.v1`) | `go2_agx/cloud/` | `go2_agx_ros2/cloud_status.py` (node name `cloud_publisher`), same envelope and payloads | ported; unit tests compare with the recon fixtures; Docker test passed on Jazzy and Humble (`odin.pose.v1` from odometry + TF, status, yolo, florence event). Not run against the JSON schemas in `go2_agx/cloud/schemas` |
| `yolosvc` :8750, `florence` :8740 (`odin-gpu`) | `go2_agx/agx/docker/Dockerfile.gpu` | **unchanged**: plain HTTP, no ROS | none |
| ONS2: `map_planner`, NeuPAN, `mission_manager`, `sliding_map`, `pc_to_scan`, `atomic_move` | `ros_ws/src` | `ros2_ws/src` (upstream ROS 2) | **builds on Humble aarch64** (28 Nov: all 12 packages of `ros2_ws`, Odin1 driver `f51051f` included, in `ros:humble-ros-base` arm64; two fixes in `2048fba`). Not yet run on the Orin; build with `MAKEFLAGS=-j1` or `-j2` (the compiler runs out of memory at 8 GB with more) |
| Go2 legs `unitree_control` / `vel_to_sdk` (Unitree SDK2) | `ros_ws/src/unitree_control` | new ROS 2 package (SDK2 already speaks DDS; or `unitree_ros2`). Keep: stand up on start, sit down on stop, zero on timeout | **to do, highest risk** |
| Safety gate `ons2_safety_gate_ros1.py` | `ros_ws/scripts/` | ROS 2 port, same 3 s rule (pose, lidar, TF quiet → cancel + zero) | to do; test it this time (the guide says "not tested") |
| `launch_gate.py`, `go2_body_marker.py`, `yolo_debug_compress.py` | `ros_ws/scripts/`, `scripts/` | ROS 2 ports | to do |
| Foxglove bridge :8765, rosbridge :9090 | `ons2-go2` | `foxglove_bridge`, `rosbridge_server` (ROS 2); same ports | to do. The supervisor already handles ROS 2 rosbridge (`--ros 2`, dm-voice_robot_demo) |
| `odin-bridge` (`ros1_bridge:go2`) | not in the repo | **removed**: Pulse (`ardia-pulse-go2-odin`) is already ROS 2 and subscribes directly | removal |
| `ons2_start.sh` / `ons2_go2_agx.sh` (tmux, gates, `--with-*` flags) | `go2_agx/go2/`, `scripts/` | ROS 2 launch per layer with the same flags. `--with-bridge` stays opt-in | to do |
| `test_stack.sh`, `walk_monitor.py`, `install.sh`, `build_images.sh`, `push/pull_images.sh` | `go2_agx/` | ROS 2 checks (`ros2 topic`/`service`), same 42 checks, same test order | to do |
| Images `ons2:go2`, `odin-yolo:0144`, `odin-drv:0144`, base `odin-nav:drv0144` | `docker/`, `go2_agx/` | Humble images on L4T r36.4, arm64. ECR `go2-demo:*-2.0.0` | to do |

Contracts that must not change: topic names and types, `/yolo/command` and `/yolo/console` texts,
`/florence/objects_3d` JSON, service names (`/waypoint_manager/cancel`, `/map_planner/plan`,
`/atomic_move/turn`), and the `odin.*.v1` cloud messages. The supervisor's assumptions are listed in
dm-voice_robot_demo `docs/GO2_SUPERVISOR.md` §9. Checked 28 Nov (go2_agx/ros2/README.md §4): `MissionStatus.state`
stays text (same .msg in ROS 1 and ROS 2); `Detection3D` `results[].hypothesis.class_id` is the YOLO class number
as text, with `score` beside it, and the box centre in the camera frame (`header.frame_id` `camera_link`).

## Order

1. **Sim first** (no robot): the stack runs on Jazzy against Isaac (dm-voice_robot_demo
   `feat/go2-sim-isaac`). Do `list`, `go N`, `follow N`, `go F1` and the cloud messages there.
2. **Build on the Orin, legs off.** Humble images, Odin1 driver, relocalization, perception, ONS2.
   Run `test_stack.sh` in its ROS 2 form; the target is the same 42 checks.
3. **Legs bridge, on the stand / remote in hand:** stand, `/cmd_vel` walking, sit, timeout zero,
   safety gate cut (unplug the lidar topic) → stops.
4. **The 27 Nov walk again:** `go F1` to `COMPLETED` with the cloud link (Pulse direct, no `odin-bridge`).
5. **Human QA pass, then `dev`**. No promotion before QA.

## Rollback

The ROS 1 release stays as it is: ECR `go2-demo:ons2-1.0.0`, `yolo-1.0.0`, `gpu-1.0.0`, plus
`ros1_bridge:go2`. The ROS 2 images get new tags (`*-2.0.0`) and never overwrite these
(`push_images.sh` already refuses an existing tag). Going back means stopping the ROS 2 containers
and running the ROS 1 start scripts. Keep both sets of images on the Go2 until step 5 has passed.

## Open questions

- ~~Does ONS2's ROS 2 workspace build on Humble/aarch64?~~ It builds (28 Nov, see the table). Still open: does it **run** on the Orin with the real Odin1 (L4T image, USB, relocalization)?
- Leg bridge: reuse `unitree_ros2`, or write a small rclcpp node on SDK2? Pick whichever keeps the
  stand/sit/timeout behaviour of `unitree_control`.
- Pulse and our nodes on one DDS domain: the domain ID and the Fast DDS profile (`fastdds_udp.xml`
  today).
- Security, unchanged from the guide: rosbridge, Foxglove and the camera ports have no login. ROS 2
  makes it easy to add SROS2 later, but that is not part of this move.
