# Go2 perception and command nodes on ROS 2 (`go2_agx_ros2`)

Status, 28 Nov 2026 (leg bridge and safety gate: 29 Nov, §6): ported and tested in Docker (stubs, no robot, no Isaac) on **Jazzy** (Ubuntu 24.04,
Python 3.12) and **Humble** (Ubuntu 22.04, Python 3.10). The leg bridge was run on the real Go2 on 30 Nov (§7, "On the robot"); the rest has not run on the Go2 or in Isaac Sim yet.

The ROS 1 originals are unchanged and still run on the real Go2. The ROS 2 package is
`ros2_ws/src/go2_agx_ros2`. The sim stack (dm-voice_robot_demo `docs/GO2_SIM.md`) uses it now; the real Go2
can move to it later (the Odin1 driver recommends Humble, so the package keeps to APIs that exist in both).

## 1. What was ported

| ROS 1 (unchanged) | ROS 2 executable (node name) | Notes |
|---|---|---|
| `go2_agx/agx/yolo_gpu/yolo_detector_gpu.py` | `yolo_detector` (`yolo_detector`) | Same letterbox, HTTP request to `:8750`, depth (20th percentile in the box), pinhole unprojection, ignore list, `/yolo/set_conf`. No torch: YOLOv5 `scale_boxes` and the box drawing are re-implemented with numpy/cv2. |
| `scripts/yolo_cmd_bridge.py` | `yolo_cmd_bridge` (`yolo_cmd_bridge`) | Every command, every console text, the follow safety rules and the black box log. |
| `go2_agx/agx/florence_cmd_relay.py` | `florence_relay` (`florence_cmd_relay`) | Same text, same `/florence/objects_3d` JSON, `send on/off/N/all`, `clean`. |
| `go2_agx/cloud/cloud_publisher.py` | `cloud_status` (`cloud_publisher`) | Same envelope and payloads (`odin.pose.v1` 2 Hz, `odin.detections.yolo.v1`, `odin.status.v1`, `odin.detections.florence.v1`). |
| frame server `:8730` (`inspection_perception.capture.ros1_odin_node`) | not ours: Manifold Odin-perception's ROS 2 adapter | See section 3. |

The model services `yolo_gpu_service.py` (`:8750`) and `florence_service.py` (`:8740`) have no ROS and are
used unchanged. The ROS nodes have no GPU code.

Pure logic is split from ROS I/O in `go2_agx_ros2/logic/` (`console.py`, `geometry.py`, `cloud.py`,
`florence.py`, no ROS imports) and tested with pytest against the recon fixtures in `test/fixtures/`
(real ROS 1 messages from the Go2, 28 Nov 2026). The tests check, among others, that the `list` table and the
Florence-2 distances text are byte-identical to the ROS 1 console, and that the supervisor's own regular
expressions (`go2_stack.py` `_ROW`, `_FLO_ROW`, `_FOLLOW`, `_FOLLOW_LOST`) parse our lines.

## 2. How to run

```sh
cd ros2_ws
colcon build --packages-select nav_interfaces atomic_move go2_agx_ros2
source install/setup.bash
ros2 launch go2_agx_ros2 go2_agx_perception.launch.py use_sim_time:=true \
    yolo_url:=http://127.0.0.1:8750 florence_url:=http://127.0.0.1:8740 \
    camera_info_topic:=/odin1/camera_info frame_server:=true odin_perception_dir:=/opt/odin-perception
```

Launch arguments (defaults): `use_sim_time` (false), `yolo_url`, `florence_url`, `rgb_topic`
(`/odin1/image/undistorted`), `depth_topic` (`/odin1/depth_img_competetion`), `camera_frame` (`camera_link`),
`calib_file` (`/calib.yaml`; `none` to skip), `camera_info_topic` (empty), `fx fy cx cy` (0 = not set),
`conf_thres` (0.25), `cloud_config` (`config/cloud_status_sim.yaml`, robot_id `unitree-go2-sim-000`),
`map_name` (empty), `log_dir` (`~/ons2/logs`, black box `follow_blackbox.log`), `their_console_tmux` (empty),
`frame_server` (false), `frame_server_port` (8730), `odin_perception_dir` (`/opt/odin-perception`).

Intrinsics, first match wins: `fx/fy/cx/cy` parameters, then `calib_file` (Odin1 `calib.yaml`), then
`camera_info_topic` (CameraInfo `k`). The detector falls back to the built-in Odin1 values (as ROS 1);
the Florence relay gives no 3D without intrinsics (as ROS 1).

Robot profile for the ONS2 ROS 2 bringup in sim: `robots/go2_agx_sim/robot.yaml` (copy of upstream
`robots/go2_sim/robot.yaml` @ `0a0b73a`; the mount is the simulator's calibration, sensor at
[0.313, -0.025, 0.086] in the body frame).

### Test (Docker, arm64 or amd64)

```sh
go2_agx/ros2/test/run_test.sh            # jazzy and humble; or: run_test.sh jazzy
```

`go2_agx/ros2/test/`: `Dockerfile` (two stages, `test` and `sdk`; `test` is FROM `ros:<distro>-ros-base` + vision_msgs, tf2_ros, rosbridge_server,
cv-bridge; builds `nav_interfaces`, `atomic_move`, `go2_agx_ros2`; clones Odin-perception @ `9bc24a0`),
`inside_test.sh`, `check_rosbridge.py` (talks only through rosbridge `:9090`, as the supervisor does) and
`stubs/` (fake `:8750` that returns one person box and one ignored airplane box, fake `:8740`, stub ONS2
services with their real ROS 2 names and types, synthetic Odin1: image + depth + odometry + TF + map +
CameraInfo). The container runs with `--network none`. Output: `go2_agx/ros2/test/out/<distro>/`
(`rosbridge_shapes.json` = the first message of every topic and every service response exactly as rosbridge
delivered it; `logs/`).

Results 28 Nov 2026 (both distros): 31 unit tests passed; 27 end-to-end checks passed, 0 failed:
detections 3D from the synthetic image + depth (person, `class_id "0"`, z 2.00 m in `camera_link`);
`list` text = ROS 1 format; `go 1` called `/map_planner/plan` and published `/move_base_simple/goal`
(mission `NAVIGATING`); `follow 1` set dynamic mode, printed `> follow person: 2.4 m, +2 deg - walking`,
published `/waypoint_manager/dynamic_goal`; `stop` cancelled; Florence `person` gave `Sent to YOLO as F1`,
`/florence/objects_3d`, the cloud event and `F1` in `list`; `odin.pose.v1` = (1.0, 0.5, yaw 0.3) from
`/odin1/odometry` + TF; frame server `:8730` `X-Frame-Stamp-Ns` equal to a `/yolo_detections` stamp.

## 3. Frame server `:8730`

Manifold Odin-perception (Apache-2.0, commit `9bc24a0`) **has a working ROS 2 node**:
`inspection_perception/adapters/ros2_capture.py` (frame source `capture/ros_odin_node.py`, rclpy, BEST_EFFORT
depth 1, plus `POST /annotate` -> `/inspection/annotated/compressed`). Same HTTP API as the ROS 1 node:
`GET /latest.jpg` (headers `X-Frame-Seq`, `X-Frame-Stamp-Ns`, `X-Frame-Id`, `X-Frame-Topic`,
`X-Frame-Encoding`, `X-Frame-Age-Ms`), `GET /meta.json`, `GET /healthz`, `POST /annotate`. So we did not write
one. Run it (or `frame_server:=true` in the launch file, which does exactly this):

```sh
cd /opt/odin-perception && PYTHONPATH=. python3 -m inspection_perception.adapters.ros2_capture \
    --raw-topic /odin1/image/undistorted --prefer raw --long-side 0 --host 0.0.0.0 --port 8730
```

Two traps: there is **no `--serve` flag** (it always serves; the ROS 1 node needs `--serve`), and the default
`--long-side 768` shrinks the frame: keep `--long-side 0`, or Florence-2 boxes no longer match the
1600x1296 depth image (the relay then answers "depth ... does not match the photo").
Tested: `meta.json` `{"has_frame": true, "width": 1600, "height": 1296, "topic": "raw", ...}`; the `stats` now
also has an `annotate` part.

## 4. ROS 1 -> ROS 2 differences

### 4.1 Things that changed for every client

- **Latched topics are `transient_local`** (reliable, depth 1): `/yolo/console`, `/yolo_class_names`,
  `/florence/result`, `/florence/objects_3d`, `/cloud_gateway/status`. rosbridge (ROS 2) matches the
  publishers' durability, so a rosbridge client still gets the last value on subscribe (observed in the test).
- **Header**: `{"stamp": {"sec", "nanosec"}, "frame_id"}`. There is no `seq`, and `secs/nsecs` are now
  `sec/nanosec`.
- **Quaternion defaults** are `w: 1.0` in ROS 2 (ROS 1 messages showed `w: 0.0` for unset orientations).
- **rosbridge type names** are `pkg/msg/Type` and `pkg/srv/Type` (`pkg/Type` is also accepted).
- **Node names** are kept (`yolo_detector`, `yolo_cmd_bridge`, `florence_cmd_relay`, `cloud_publisher`);
  `/rosapi/nodes` lists them with a leading slash.
- The `/cmd_vel` black box names the **publisher nodes of `/cmd_vel`** (ROS 2 has no per-message callerid).

### 4.2 Camera frame (important for the sim harness)

The detections are in the Odin1 **optical** frame (x right, y down, z forward). ROS 1 left
`/yolo_detections_3d` `header.frame_id` empty and every consumer used `camera_link`. ROS 2 writes it
explicitly: `"frame_id": "camera_link"` (parameter `camera_frame`).

On the real Go2, `camera_link` comes from the Odin1 driver's TF: `odin1_base_link -> lidar_link ->
camera_link`, with `lidar_link -> camera_link` = translation (0.04354, -0.01748, -0.02099), rotation
(x -0.5063, y 0.4978, z -0.4978, w 0.5063) (recon `tf.jsonl`). **The sim must publish the same two frames**
(`odin_sim_extras`), or set `camera_frame` to an optical frame that exists.

Do **not** use ONS2's static `odin1_camera_link` (published by both the ROS 1 and the ROS 2 bringup, also
upstream `0a0b73a`): its rotation (0.497, -0.499, 0.499, 0.504) is the **inverse** of the optical rotation.
A point 2 m ahead on the optical axis lands 2 m to the right of the robot in that frame
(`test_geometry.py::test_ons2_odin1_camera_link_is_not_optical`). Worth reporting upstream.

### 4.3 vision_msgs (same in Humble 4.1.x and Jazzy 4.1.1)

| | ROS 1 (Noetic) | ROS 2 (Humble, Jazzy) |
|---|---|---|
| class | `results[0].id` (int) | `results[0].hypothesis.class_id` (**string**, `"56"`) |
| score | `results[0].score` | `results[0].hypothesis.score` |
| 2D centre | `bbox.center.x`, `.y` (Pose2D) | `bbox.center.position.x`, `.y` (Pose2D with `position` + `theta`) |
| 3D | `bbox.center.position`, `bbox.size` | same |
| other | `source_cloud` (empty PointCloud2) | removed; new `id` (string, empty) |

The supervisor's `parse_detections_3d` must read
`int(res["hypothesis"]["class_id"])` and `res["hypothesis"]["score"]` instead of `res["id"]`, `res["score"]`.

### 4.4 Exact rosbridge JSON (ROS 2), as captured in the test

`/yolo_detections_3d` (`vision_msgs/msg/Detection3DArray`; only published when not empty, as ROS 1):

```json
{"header": {"stamp": {"sec": 1795900552, "nanosec": 860480296}, "frame_id": "camera_link"},
 "detections": [{"header": {"stamp": {"sec": 0, "nanosec": 0}, "frame_id": ""},
   "results": [{"hypothesis": {"class_id": "0", "score": 0.88},
                "pose": {"pose": {"position": {"x": 0.0, "y": 0.0, "z": 0.0},
                                  "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}},
                         "covariance": [0.0, "... 36 values"]}}],
   "bbox": {"center": {"position": {"x": -0.049, "y": 0.071, "z": 2.0},
                       "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}},
            "size": {"x": 0.5, "y": 2.0, "z": 0.01}},
   "id": ""}]}
```

`/yolo_detections` (`vision_msgs/msg/Detection2DArray`, every frame, same `header.stamp` as the image and the
3D message; `frame_id` = the image's, empty from the Odin1 driver):
`{"header": {...}, "detections": [{"header": {...}, "results": [{"hypothesis": {"class_id": "0", "score": 0.88}, "pose": {...}}], "bbox": {"center": {"position": {"x": 800.0, "y": 700.0}, "theta": 0.0}, "size_x": 200.0, "size_y": 800.0}, "id": ""}]}`

`/yolo_class_names` (`std_msgs/msg/String`, latched): `{"data": "{\"0\": \"person\", \"56\": \"chair\", ...}"}` (unchanged).

`/yolo/console` (`std_msgs/msg/String`, latched): `{"data": "<text>"}`, **unchanged text**. Example:

```
> list
Objects (last frame) - use: go N | follow N | stop
 #   Class        Conf    Dist      Direction
  1  person       0.88    2.00 m   ahead

Florence-2 objects ('person', found 0 s ago, kept 10 min) - use: go F1
  F1  person 1           2.36 m   ahead

--- their yolo console ---
(their object_query_node is not part of the ROS 2 stack)
```

Only the part after `--- their yolo console ---` differs (the supervisor stops parsing there). Follow lines
are unchanged: `> follow person: 2.4 m, +2 deg - walking`.

`/florence/result` (`std_msgs/msg/String`, latched): `{"data": "> person\nworking ..."}`, then
`{"data": "> person\nFound 1 \"person\" ...\nDistances (lidar, 0.1 s from the photo):\n  #1 person 1          2.00 m  ahead\nSent to YOLO as F1 ('list', 'go F1'). Not wanted? 'clean'.\nYOLO also knows 'person' (its own numbers are in 'list' too)."}` (unchanged).

`/florence/objects_3d` (`std_msgs/msg/String`, latched; unchanged JSON, `n` is an integer, camera frame):
`{"data": "{\"phrase\": \"person\", \"seq\": 1, \"stamp\": 1795900557.661133, \"frame\": \"camera_link\", \"objects\": [{\"n\": 1, \"name\": \"person 1\", \"label\": \"person\", \"x\": -0.049, \"y\": 0.071, \"z\": 2.0, \"dist\": 2.0006, \"direction\": \"ahead\"}]}"}`; after `clean`: `{"cleared": true, "objects": []}`.

`/cloud_gateway/telemetry` (`std_msgs/msg/String`; unchanged envelope; `robot_id` from the config, sim
`unitree-go2-sim-000`):
`{"data": "{\"schema_version\":\"1.0.0\",\"message_id\":\"8db9...\",\"timestamp\":\"2026-11-28T21:15:53.005Z\",\"source\":\"odin_cloud_publisher\",\"robot_id\":\"unitree-go2-sim-000\",\"env\":\"dev\",\"fleet\":\"madeira-lab\",\"payload\":{\"kind\":\"odin.pose.v1\",\"seq\":16,\"t_robot\":1795900553.006,\"map\":\"sim_test\",\"relocalized\":true,\"speed\":0.2,\"x\":1.0,\"y\":0.5,\"yaw\":0.3,\"tf_age_ms\":0.0}}"}`.
The pose is still the **sensor** (`odin1_base_link`), not `base_link`. `odin.detections.yolo.v1`:
`{"kind":"odin.detections.yolo.v1","seq":..,"t_robot":..,"image_stamp":..,"objects":[{"class":"person","confidence":0.88,"distance_m":2.0,"bearing_deg":-1.4,"map_x":2.93,"map_y":1.2}]}`.

`/cloud_gateway/status` (`std_msgs/msg/String`, latched; unchanged):
`payload = {"kind":"odin.status.v1","seq":1,"t_robot":..,"map":{"name":"sim_test","resolution_m":0.05,"origin":{"x":-1.0,"y":-0.5,"yaw":0.0},"width":40,"height":20,"sha256":"...","reloc_map":null,"s3_key":null},"nav":{"state":"IDLE","mission_id":"","waypoint_idx":0,"total_waypoints":0,"goal":null,"distance_to_target_m":0.0,"progress_percent":0.0,"linear_vel":0.0,"angular_vel":0.0},"stack":{"inputs":{"odometry":0.07,"tf_map":0.0,"yolo":0.13,"nav_status":0.2,"florence":null},"yolo_hz":0.2}}`.
`/cloud_gateway/events`: `odin.detections.florence.v1`, unchanged.

`/waypoint_manager/status` (`nav_interfaces/msg/MissionStatus`; same fields as ROS 1; `state` is text):
`{"state": "IDLE", "mission_id": "", "current_waypoint_idx": 0, "total_waypoints": 0, "current_target": {"position": {...}, "orientation": {..., "w": 1.0}}, "dwell_remaining_sec": 0.0, "progress_percent": 0.0, "distance_to_target_m": 0.0, "linear_vel": 0.0, "angular_vel": 0.0}`

### 4.5 Services (ROS 2 names and fields; checked in our fork `origin/dev` and upstream `0a0b73a`)

| Service | Type | Request | Response |
|---|---|---|---|
| `/map_planner/plan` | `nav_interfaces/srv/PlanPath` | `{"goal": PoseStamped, "shadow_only": bool}` | `{"success": bool, "message": str, "path": nav_msgs/Path}` |
| `/atomic_move/turn` | `atomic_move/srv/Turn` | `{"angle": float32}` (deg, + = left, relative) | `{"success": bool, "message": str}` |
| `/waypoint_manager/cancel` | `std_srvs/srv/Trigger` | `{}` | `{"success": bool, "message": str}` |
| `/waypoint_manager/set_dynamic_mode` | `std_srvs/srv/SetBool` | `{"data": bool}` | `{"success": bool, "message": str}` |
| `/waypoint_manager/start_mission` | `nav_interfaces/srv/StartMission` | `{"waypoints": [{"x","y","yaw","dwell_sec","name"}], "loop": bool, "temporary": bool}` | `{"success", "message", "mission_id"}` |

rosbridge: `{"op": "call_service", "service": "/map_planner/plan", "args": {...}, "id": "c1"}` ->
`{"op": "service_response", "service": "/map_planner/plan", "values": {"success": true, "message": "ok", "path": {"header": {...}, "poses": [...]}}, "result": true, "id": "c1"}`.

The `.srv`/`.msg` files of `PlanPath`, `StartMission`, `MissionStatus`, `Waypoint` and `Turn` are identical in
ROS 1 and ROS 2 (fork and upstream; upstream changed no interface since our fork point). Names:
`map_planner` serves `~/plan` (node `map_planner` -> `/map_planner/plan`); `atomic_move` serves `~/turn`
(node `atomic_move` -> `/atomic_move/turn`); `mission_manager` uses absolute `/waypoint_manager/*` names.
`/waypoint_manager/set_dynamic_mode`, `/waypoint_manager/dynamic_goal` and `/waypoint_manager/follow_search`
exist only with `enable_dynamic_mode: true` (and not with the SRU local planner). Upstream `0a0b73a` changed
behaviour, not names: `atomic_move` turn tolerance 20 -> 5 deg and a stop group (`/neupan/stop` aborts a turn
faster), `use_sim_time` launch arguments, map_planner/mission_manager replan and safety changes, a new
`sru_nav` package. In ROS 2 the map name is no longer a global parameter (`/map_planner/map_file_name` in
ROS 1): `cloud_status` reads `map_name`, then `$ONS2_MAP`, then `yaml_filename` of `/map_server`.

## 5. Not ported, and why

- **THEIR `object_query_node` console** (ROS 1 `yolo_ros`, driven through tmux by `list` and bare words):
  not in the ROS 2 stack. The answer keeps the `--- their yolo console ---` separator followed by one line.
  `their_console_tmux:=<session:window>` restores the old typing if such a node exists.
- **`auto_nav_mode`** of the detector (a demo that published `/cmd_vel` from detections): motion does not
  belong in the perception node; it was off on the robot.
- **`transform_to_target_frame`** of the detector: defined but never used for the published messages.
- **AWS upload**: there was none in `cloud_publisher.py` (the Pulse `cloud_gateway` forwards the strings),
  and there is none here. Nothing leaves the machine unless that separate gateway runs.
- The ROS 1 frame server (`ros1_odin_node`): replaced by Odin-perception's own ROS 2 adapter (section 3).

Small behaviour notes: an exception while handling a `/yolo/command` is now answered on `/yolo/console`
(`> cmd\nError: ...`) instead of dying silently in its thread; `send` with no number on `/florence/command`
answers the usage instead of failing silently; the detector skips 3D (with a warning) when the depth image
size differs from the colour image instead of reading clipped pixels.

## 6. Leg bridge (`go2_leg_bridge`) and safety gate (`safety_gate`, `launch_gate`)

Status 29 Nov 2026: ported and tested **without a robot** (fake SDK in Docker, Jazzy and Humble; real Unitree SDK2
build and start on both). The leg bridge was run on the Go2 on 30 Nov (no walking at speed); the results and the checklist are in
§7 ("On the robot").

### 6.1 Design choice: small rclcpp node on Unitree SDK2 (not `unitree_ros2`)

Primary sources read: `unitreerobotics/unitree_sdk2` @ `b7fec60` (README, CMake, `sport_client.hpp`, `sport_api.hpp`,
`thirdparty/include/dds/version.h`) and `unitreerobotics/unitree_ros2` @ `668d1ec` (README, `setup.sh`, examples).

- **SDK2** ships `libunitree_sdk2.a` for aarch64 and x86_64 plus its own CycloneDDS **0.10.2** (`libddsc.so.0`,
  `libddscxx.so.0`). `SportClient` gives exactly the calls ROS 1 used (`StandUp`, `BalanceStand`, `FreeWalk`,
  `FreeAvoid`, `ClassicWalk`, `Move`, `StopMove`, `StandDown`), with return codes.
- **`unitree_ros2`** has no SportClient node: you publish `unitree_api/msg/Request` (api_id 1008 = Move, JSON
  parameters) and it requires the **whole ROS 2 process to run on `rmw_cyclonedds_cpp`** with `CYCLONEDDS_URI` bound
  to the robot NIC (its `setup.sh`). Our stack (ONS2, Pulse, `fastdds_udp.xml`) runs on Fast DDS; moving the graph to
  Cyclone or mixing RMWs in one domain is a larger and riskier change, and we would re-implement the RPC/return-code
  handling SportClient already does.
- So: the ROS 1 design kept, ROS 2 on the outside. ROS 2 (default Fast DDS, any `ROS_DOMAIN_ID`) and the SDK's own
  CycloneDDS (domain 0, robot NIC) are **two separate DDS stacks in one process**, as roscpp + SDK2 were in ROS 1.
  Recommendation: `ROS_DOMAIN_ID` not 0, so Fast DDS does not discover the Go2's internal participants.
- **Library clash, handled:** a ROS install with `rmw_cyclonedds_cpp` has its own `libddsc.so.0` (0.10.5) on
  `LD_LIBRARY_PATH`. The node is linked with `DT_RPATH` = the SDK lib dir (`--disable-new-dtags`), which wins over
  `LD_LIBRARY_PATH`; `ldd` shows the SDK's libraries on both distros. The node also started and stopped with
  `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` (ROS and SDK then share the SDK's 0.10.2), but that is not the supported setup.
- SDK calls sit behind a small interface (`include/go2_leg_bridge/sport_api.hpp`); the logic
  (`bridge_core.cpp`, no ROS) is unit-tested with `FakeSportApi`, which records every call.

### 6.2 Behaviour (ROS 1 -> ROS 2)

| | ROS 1 `unitree_vel_controller` | ROS 2 `go2_leg_bridge` |
|---|---|---|
| Node | `vel_to_sdk`, respawn 3 s | same name, same respawn (`respawn:=false` to disable). A respawn stands up again |
| Opt-in | `ons2_start.sh --with-bridge` launched it at all | `enable_motion:=true` (default **false**: connects and publishes the state, never stands/moves/sits) |
| Start | SDK init, StandUp, 1 s, BalanceStand, 1 s, FreeWalk, FreeAvoid(false) | same order and pauses (`stand_on_start`, `free_walk`, `free_avoid`, `settle_sec`) |
| `/cmd_vel` | `Move(linear.x, linear.y, angular.z)`, no limit | same, clamped per axis: `max_linear_vel` 0.625 (vx, vy), `max_angular_vel` 0.875 (= `robots/go2/robot.yaml` bridge.common, = NeuPAN `max_speed`); non-finite -> zero. Subscription best effort depth 1 (matches reliable and best-effort publishers) |
| Stale `/cmd_vel` | **nothing** (relied on the planner and the Go2 firmware) | after `cmd_vel_timeout` 0.5 s (profile value): `Move(0,0,0)` once, retried each 50 ms tick until the SDK returns 0 |
| Stop | SIGINT/SIGTERM handler called StopMove + StandDown inside the signal handler | rclcpp's handler ends spin, then StopMove + StandDown from main (`sit_on_stop`). launch waits 30 s before SIGTERM |
| Extras | `/unitree/classic_walk_mode` (SetBool), `/unitree/sport_mode_state` (Float32MultiArray, 19 values) | same names, same layout |
| NIC | `UNITREE_NETWORK_INTERFACE`, 192.168.123.x, eth0, eth10 | same (`network_interface:=auto`) |
| SDK RPC timeout | 10 s | 10 s (`sdk_timeout_sec`) |

Run: `ros2 launch go2_leg_bridge go2_leg_bridge.launch.py [enable_motion:=true]`; dry run without SDK:
`fake:=true enable_motion:=true fake_call_log:=/tmp/calls.log`.

### 6.3 Safety gate and launch gate

`ros2 run go2_agx_ros2 safety_gate` (node `ons2_safety_gate`): same rule as ROS 1 (odometry `/odin1/odometry`,
`/scan` with at least 5 ranges in (0.05, 30) m, TF `map -> base_link`; quiet > 3 s after a 10 s grace
(`ONS2_SAFETY_STARTUP_GRACE_SEC` or `startup_grace_sec`); checked at 1 Hz, so a trip comes 3-4 s after the last message).
Actions, once per trip: `/neupan/stop` (Empty, reliable depth 1, as mission_manager), `/sru/cmd_vel_enable` false
(transient_local = ROS 1 latch), `/waypoint_manager/cancel` (Trigger, async; warns if the service is absent), zero
`/cmd_vel` at 20 Hz until all streams are back. Topic names are parameters (ROS 1 read stop/enable from
`/mission_manager/*`; ROS 2 has no global parameters). Upstream `ros2_ws/scripts/node_health_monitor.py` has a
similar gate built in; run one or the other, not both.

`ros2 run go2_agx_ros2 launch_gate --wait-topic T --timeout S | --wait-tf P C --timeout S [--soft]`: same texts
(`topic-ready`, `tf-ready`, `...-timeout`) and exit codes (0/1/2) as ROS 1, so the start scripts' `ons2_wait_for` greps work.

### 6.4 Tests (29 Nov 2026, Docker arm64, `--network none`)

`go2_agx/ros2/test/run_test.sh` now also builds `go2_leg_bridge` (fake SDK only) and runs, after the perception test:
`colcon test` of `go2_leg_bridge` (gtest, 13 tests) and `check_legs_gate.py` (34 checks). Results, Jazzy and Humble:
unit 40 passed (31 + 9 gate), perception e2e 27/27, leg gtest 13/13, legs+gate 34/34.
Measured: stale zero 0.541 s (Jazzy) / 0.517 s (Humble) after the last `/cmd_vel`; gate cancel after odometry /
scan / TF loss 3.81 / 4.05 / 3.99 s (Jazzy), 3.05 / 3.05 / 3.07 s (Humble); 20-21 zero `/cmd_vel` per second.

Real SDK: stage `sdk` of the Dockerfile + `sdk_smoke.sh` (SDK2 `b7fec60`, `-DGO2_LEG_BRIDGE_REQUIRE_SDK=ON`, `MAKEFLAGS=-j2`):
builds on Humble (gcc 11.4) and Jazzy (gcc 13.3), `ldd` shows `/opt/unitree_robotics/lib/libddsc.so.0`, the node
starts on `lo` with `enable_motion:=false` and exits 0 on SIGINT. This build found a real bug before the robot
did: constructing `SportClient` before `ChannelFactory::Init` segfaults inside the SDK; the client is now created
in `Init()`.

Not proven without the robot (first robot run: §7): the SDK talking to a real Go2 (RPC return codes, timing), what the Go2 does when Move
stops arriving (crash case), StandDown from a walk, the gate against the real Odin1 driver's QoS and rates.

## 7. Moving the robot stack to ROS 2 (plan, status, robot checklist)

Branch `feat/go2-agx-ros2`, based on `dev` at `046ba22`. The starting point is the Go2 + Odin1 stack
as described in Toni's stack guide of 27 Nov 2026 (`go2_agx/README.md`, `go2_agx/cloud/README.md`).
That stack passed `test_stack.sh all` 42/42 and the `go F1` walk. The guide calls the ECR scripts and
`walk_monitor.py` "not pushed yet"; they are in `dev` now (`23210ea`..`046ba22`).

Decision (owner, 28 Nov 2026): move everything to ROS 2, our own code included, unless something cannot be moved.

### Why the OS does not change

- **The Odin1 itself:** a USB device with Manifold firmware. There is no ROS on it.
- **The ROS version:** set by the driver on the Jetson. Manifold's `odin_ros_driver` supports ROS 2
  Humble on Ubuntu 22.04, and the fork already has it at `ros2_ws/src/odin_ros_driver`.
- **The Jetson:** runs JetPack 6 (L4T r36.4), which is Ubuntu 22.04, the base for Humble. ROS 1 is
  there only because we built the images on `ros:noetic-ros-base`.
- **Target:** ROS 2 Humble on the robot. The cloud sim (dm-voice_robot_demo `docs/GO2_SIM.md`) runs
  Jazzy, so all our code must build and pass its tests on both distros.

### Component map (from the stack guide)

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
| Go2 legs `unitree_control` / `vel_to_sdk` (Unitree SDK2) | `ros_ws/src/unitree_control` | `ros2_ws/src/go2_leg_bridge` (rclcpp + Unitree SDK2, node `vel_to_sdk`; design in go2_agx/ros2/README.md §6) | **ported; tested without a robot (29 Nov)**. Fake SDK, Docker, Jazzy and Humble: 13/13 gtest + 19 end-to-end checks (stand-up order and 1 s settles, `/cmd_vel` -> `Move`, limits 0.625/0.875, stale `/cmd_vel` -> one `Move(0,0,0)` after 0.52-0.55 s, SIGINT and SIGTERM -> `StopMove` + `StandDown`, `enable_motion:=false` -> no motion call). Real SDK2 (`b7fec60`, aarch64) builds and the node starts and stops cleanly on both distros (no robot, `enable_motion:=false`). **On the real Go2 (30 Nov, no walking at speed): connect, 300 Hz state, `enable_motion:=false` ignores `/cmd_vel`, stand-up, stale stop at 0.53 s, StandDown, SIGINT stop, respawn re-stands.** Open: walking above 0.1 m/s, `kill -9` while walking; see "On the robot" |
| Safety gate `ons2_safety_gate_ros1.py` | `ros_ws/scripts/` | `go2_agx_ros2` `safety_gate` (node `ons2_safety_gate`), same 3 s rule (rule in `logic/safety_gate.py`) | **ported; tested without a robot (29 Nov)**, Jazzy and Humble: 9 unit tests; end-to-end, odometry, scan and TF each stopped in turn -> `/waypoint_manager/cancel` 3.05-4.05 s after the last message (3 s rule + 1 Hz check, as ROS 1), `/neupan/stop`, `/sru/cmd_vel_enable` false, zero `/cmd_vel` at 20 Hz (20-21 per s), the leg bridge got only `Move(0,0,0)`, released when the stream came back. Not on the robot yet. The start scripts do not start it yet (ROS 1 ran it from the health window) |
| `launch_gate.py`, `go2_body_marker.py`, `yolo_debug_compress.py` | `ros_ws/scripts/`, `scripts/` | ROS 2 ports | `launch_gate.py`: **ported** (`ros2 run go2_agx_ros2 launch_gate`, same arguments, texts and exit codes 0/1/2; 5 Docker checks on both distros). `go2_body_marker.py`, `yolo_debug_compress.py`: to do |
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

### Order

1. **Sim first** (no robot): the stack runs on Jazzy against Isaac (dm-voice_robot_demo
   `feat/go2-sim-isaac`). Do `list`, `go N`, `follow N`, `go F1` and the cloud messages there.
2. **Build on the Orin, legs off.** Humble images, Odin1 driver, relocalization, perception, ONS2.
   Run `test_stack.sh` in its ROS 2 form; the target is the same 42 checks.
3. **Legs bridge, on the stand / remote in hand:** stand, `/cmd_vel` walking, sit, timeout zero,
   safety gate cut (unplug the lidar topic) → stops.
4. **The 27 Nov walk again:** `go F1` to `COMPLETED` with the cloud link (Pulse direct, no `odin-bridge`).
5. **Human QA pass, then `dev`**. No promotion before QA.

### On the robot: leg bridge and safety gate

**Result of the first robot run (30 Nov 2026, Go2 Orin NX, Humble, SDK2 `b7fec60`, real SDK image; legs only, ROS 1 stack stopped):**
steps 1 and 2 passed, step 3 only in part, steps 4 and 5 not done.

- 1 passed: SDK connects, `/unitree/sport_mode_state` at about 300 Hz, `enable_motion:=false` ignores `/cmd_vel`.
- 2 passed with SIGINT (StopMove + StandDown, the robot sits). **`docker stop` (SIGTERM) does not sit the robot:** `ros2 launch`
  as PID 1 ignores SIGTERM on Humble. Run the container with `--stop-signal SIGINT`.
- 3 in part: `/cmd_vel` reaches `Move`, the stale-`/cmd_vel` zero came 0.53 s after the last message. At 0.1 m/s the
  Go2 does not step (too slow); 0.2 m/s and the 0.625 clamp were not tried.
- 4: a crash respawns the node and the robot stands up again. `kill -9` while walking was not tested.
- 5 and 6: not done (the Odin1 ROS 2 driver was not run on the Go2).
- Sport state: field 0 is the error code (1001 = lying, 100 = standing), not the mode; foot force reads 0 in this message.

The steps, for the next run:

Everything above was tested with a fake SDK and in Docker; the robot checks are these. Do it on the
stand first (legs off the ground), remote in hand, then on a clear floor. Stop at the first surprise.

**Before.** Build on the Orin (Humble): Unitree SDK2 at `b7fec60` installed in `/opt/unitree_robotics` (as in
stage `sdk` of `go2_agx/ros2/test/Dockerfile`), then `MAKEFLAGS=-j2 colcon build --packages-select go2_leg_bridge go2_agx_ros2
--cmake-args -DGO2_LEG_BRIDGE_REQUIRE_SDK=ON`. Keep the ROS 1 `ons2-go2` stack **stopped** (two bridges must never
drive the legs). Use the default RMW (Fast DDS) and a `ROS_DOMAIN_ID` other than 0 (the Go2's own DDS is domain 0).

1. **Connect, no motion** (robot lying down or on the stand):
   `ros2 launch go2_leg_bridge go2_leg_bridge.launch.py` (enable_motion defaults to false).
   Watch: log `Unitree SDK2 on network interface eth0` (or the 192.168.123.x NIC; set `network_interface:=` if wrong),
   `vel_to_sdk ready (enable_motion=false`, and `ros2 topic hz /unitree/sport_mode_state` about the SDK rate with
   sensible values (mode, foot forces). Publish a `/cmd_vel`: the robot must not move. Ctrl+C: nothing happens.
2. **Stand, on the stand:** `... enable_motion:=true`. Watch: StandUp, BalanceStand, `Switched to AI Walk mode`,
   `Disabled Unitree obstacle avoidance`. Ctrl+C: StopMove + StandDown, the robot sits. Repeat with `kill -TERM <pid>`.
3. **Walk on the stand:** `ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"`; the legs step.
   Stop the publisher with Ctrl+C: log `/cmd_vel stale for 0.5x s -> Move(0, 0, 0)` and the legs stop within ~0.6 s.
   Send `{linear: {x: 2.0}}` and check `ros2 topic echo /unitree/sport_mode_state` velocity stays at or below 0.625.
4. **The question ROS 1 never answered:** after a crash (`kill -9 <pid>`, robot on the stand, walking at 0.2 m/s) does the
   Go2 stop by itself, and after how long? ROS 1 relied on this; our node cannot help when it is dead. The launch
   respawns after 3 s (as ROS 1) and a respawn **stands up again**. Write down the time.
5. **Safety gate:** with the Odin1 driver, ONS2 and the bridge running, start `ros2 run go2_agx_ros2 safety_gate`
   (only one gate: do not also run upstream `ros2_ws/scripts/node_health_monitor.py`, which has its own). Walk on the
   stand with a mission, then stop the Odin1 driver (or `docker stop` it). Watch within ~4 s: gate log
   `Stream loss (odom_stale,...)`, mission `CANCELLED`, the legs stop. Restart the driver: `Streams recovered`.
6. **Floor:** repeat 3 and 5 at low speed on a clear floor, then the 27 Nov `go F1` walk (step 4 of the order above).

Watch throughout: the remote's own stop works while the bridge runs; no `Move failed` warnings; SDK calls that hang
(the SDK timeout is 10 s, as ROS 1: a hung RPC stalls the bridge for that long).

### Rollback

The ROS 1 release stays as it is: ECR `go2-demo:ons2-1.0.0`, `yolo-1.0.0`, `gpu-1.0.0`, plus
`ros1_bridge:go2`. The ROS 2 images get new tags (`*-2.0.0`) and never overwrite these
(`push_images.sh` already refuses an existing tag). Going back means stopping the ROS 2 containers
and running the ROS 1 start scripts. Keep both sets of images on the Go2 until step 5 has passed.

### Open questions

- ~~Does ONS2's ROS 2 workspace build on Humble/aarch64?~~ It builds (28 Nov, see the table). Still open: does it **run** on the Orin with the real Odin1 (L4T image, USB, relocalization)?
- ~~Leg bridge: reuse `unitree_ros2`, or write a small rclcpp node on SDK2?~~ A small rclcpp node on SDK2
  (`go2_leg_bridge`), reasons in go2_agx/ros2/README.md §6. Open for the robot: the questions in "On the robot" below.
- Pulse and our nodes on one DDS domain: the domain ID and the Fast DDS profile (`fastdds_udp.xml`
  today).
- Security, unchanged from the guide: rosbridge, Foxglove and the camera ports have no login. ROS 2
  makes it easy to add SROS2 later, but that is not part of this move.
