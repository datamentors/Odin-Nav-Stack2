# Go2 stack on ROS 2: perception, commands, legs, safety gate

**Status, 30 Nov 2026.** Everything here is ported and passes its tests in Docker on **Humble** (Ubuntu 22.04,
Python 3.10) and **Jazzy** (Ubuntu 24.04, Python 3.12), with stubs in place of the robot and Isaac.
On the real Go2 so far: the leg bridge, and the Odin1 ROS 2 driver with the perception nodes (§10). ONS2 navigation has
not run on ROS 2 on the Go2 yet, so neither has the safety gate. Nothing has run in Isaac Sim yet.

- Code: `ros2_ws/src/go2_agx_ros2` (Python nodes) and `ros2_ws/src/go2_leg_bridge` (C++ leg bridge).
- The ROS 1 originals are unchanged and still run the real Go2.
- The sim stack (dm-voice_robot_demo `docs/GO2_SIM.md`) uses these ROS 2 nodes now. The real Go2 moves later (§9).
- The code only uses APIs that exist in both distros: the Odin1 driver recommends Humble, the sim runs Jazzy.

## 1. What was ported

| ROS 1 original (unchanged) | ROS 2 executable | Node name | Notes |
|---|---|---|---|
| `go2_agx/agx/yolo_gpu/yolo_detector_gpu.py` | `yolo_detector` | `yolo_detector` | Same letterbox, HTTP request to `:8750`, box depth (20th percentile), pinhole unprojection, ignore list, `/yolo/set_conf`. No torch: YOLOv5 `scale_boxes` and the box drawing are redone with numpy/cv2 |
| `scripts/yolo_cmd_bridge.py` | `yolo_cmd_bridge` | `yolo_cmd_bridge` | Every command, every console text, the follow safety rules, the black box log. Three ROS 1 bugs fixed (§5) |
| `go2_agx/agx/florence_cmd_relay.py` | `florence_relay` | `florence_cmd_relay` | Same text, same `/florence/objects_3d` JSON, `send on/off/N/all`, `clean` |
| `go2_agx/cloud/cloud_publisher.py` | `cloud_status` | `cloud_publisher` | Same envelope and payloads: `odin.pose.v1` (2 Hz), `odin.detections.yolo.v1`, `odin.status.v1`, `odin.detections.florence.v1` |
| `ros_ws/scripts/ons2_safety_gate_ros1.py` | `safety_gate` | `ons2_safety_gate` | Same 3 s rule (§8) |
| `ros_ws/scripts/launch_gate.py` | `launch_gate` | anonymous | Same arguments, texts and exit codes (§8) |
| `ros_ws/src/unitree_control` (Unitree SDK2) | `go2_leg_bridge_node` (real SDK), `go2_leg_bridge_fake` | `vel_to_sdk` | Package `go2_leg_bridge` (§7) |
| Frame server `:8730` (`inspection_perception.capture.ros1_odin_node`) | not ours | | Odin-perception's own ROS 2 adapter (§6) |
| Odin1 driver, container `odin-agx` (Manifold `odin_ros_driver`, ROS 1 build) | `host_sdk_sample`, `pcd2depth_ros2_node` | | The same driver's ROS 2 build: image, headless launch and start script in `go2_agx/ros2/driver/` (§2) |
| Manifold `tf_relay_node.py` (yolo_ros): `odin1_base_link -> lidar_link -> camera_link` | two static TFs in `go2_agx/ros2/driver/odin1_headless.launch.py` | | Same values (§4.2) |

- **Model services:** `yolo_gpu_service.py` (`:8750`) and `florence_service.py` (`:8740`) have no ROS and are used
  unchanged. The ROS nodes have no GPU code.
- **Pure logic** is in `go2_agx_ros2/logic/` (`console.py`, `geometry.py`, `cloud.py`, `florence.py`, `safety_gate.py`),
  with no ROS imports. pytest checks it against the recon fixtures in `test/fixtures/`: real ROS 1 messages recorded
  on the Go2 on 28 Nov 2026. Among other things, the tests check that the `list` table and the Florence-2 distance text
  are byte-identical to ROS 1. They also check that the supervisor's own regular expressions (`go2_stack.py` `_ROW`,
  `_FLO_ROW`, `_FOLLOW`, `_FOLLOW_LOST`) parse our lines.

## 2. Run

### Perception and commands

```sh
cd ros2_ws
colcon build --packages-select nav_interfaces atomic_move go2_agx_ros2
source install/setup.bash
ros2 launch go2_agx_ros2 go2_agx_perception.launch.py use_sim_time:=true \
    yolo_url:=http://127.0.0.1:8750 florence_url:=http://127.0.0.1:8740 \
    camera_info_topic:=/odin1/camera_info frame_server:=true odin_perception_dir:=/opt/odin-perception
```

It starts `yolo_detector`, `yolo_cmd_bridge`, `florence_relay` and `cloud_status`, plus the frame server with
`frame_server:=true`. Each one restarts 3 s after a crash.

| Launch argument | Default | Note |
|---|---|---|
| `use_sim_time` | `false` | |
| `yolo_url`, `florence_url` | `http://127.0.0.1:8750`, `http://127.0.0.1:8740` | the model services |
| `rgb_topic` | `/odin1/image/undistorted` | |
| `depth_topic` | `/odin1/depth_img_competetion` | |
| `camera_frame` | `camera_link` | see §4.2 |
| `calib_file` | `/calib.yaml` | `none` skips it |
| `camera_info_topic` | empty | |
| `fx`, `fy`, `cx`, `cy` | `0.0` | 0 = not set |
| `conf_thres` | `0.25` | |
| `cloud_config` | `config/cloud_status_sim.yaml` | robot_id `unitree-go2-sim-000`. **On the real Go2, pass `go2_agx/cloud/config/cloud_publisher.yaml`** (same layout), or the messages carry the sim's identity |
| `map_name` | empty | |
| `log_dir` | `~/ons2/logs` | the black box `follow_blackbox.log` |
| `their_console_tmux` | empty | see §5 |
| `frame_server`, `frame_server_port`, `odin_perception_dir` | `false`, `8730`, `/opt/odin-perception` | see §6 |

**Camera intrinsics**, first match wins: the `fx/fy/cx/cy` parameters, then `calib_file` (Odin1 `calib.yaml`), then
`camera_info_topic` (CameraInfo `k`). With none of them, the detector uses built-in Odin1 values and the Florence
relay gives no 3D, both as in ROS 1.

**Sim robot profile** for the ONS2 ROS 2 bringup: `robots/go2_agx_sim/robot.yaml`. It is upstream
`robots/go2_sim/robot.yaml` @ `0a0b73a` with only the name changed. Its sensor mount is the simulator's calibration
(sensor at [0.313, -0.025, 0.086] in the body frame), not the real Go2's.

### Odin1 driver (on the Go2)

```sh
git submodule update --init ros2_ws/src/odin_ros_driver     # once: the driver source (commit f51051f)
docker build -f go2_agx/ros2/driver/Dockerfile -t odin-ros2-driver:humble ros2_ws/src/odin_ros_driver
go2_agx/ros2/driver/start_odin_ros2.sh                       # the ROS 1 driver (odin-agx) must be stopped first
go2_agx/ros2/driver/stop_odin_ros2.sh
```

It starts the driver, the depth node and the two `camera_link` TFs, without rviz2, in the container `odin-ros2`. The start
script handles what the first run found (§10):

- **The config path is fixed.** The driver ignores its `config_file` parameter and always reads
  `config/control_command.yaml` of its source folder, so the site config is mounted there (as the ROS 1 setup does).
- **`--ipc host`.** Fast DDS hands the 8 MB depth image to other processes through shared memory. Without it, nodes in
  other containers get no depth image at all. **Every container whose nodes use the depth image needs `--ipc host` too.**
- **The first open often fails** ("Open device failed"): one retry after 10 s, as `start_odin_agx.sh` does.
- **One driver at a time:** it refuses while the ROS 1 driver holds the Odin1.

Settings: `ODIN_CONFIG` (default `~/odin_test/control_command_agx.yaml`), `ODIN_MAPS` (default
`~/odin_test/maps/relocalization`), `ROS_DOMAIN_ID` (default 42, the domain Pulse uses), `ODIN_IMAGE`.

### Leg bridge, safety gate, launch gate

```sh
ros2 launch go2_leg_bridge go2_leg_bridge.launch.py                       # connects, never moves
ros2 launch go2_leg_bridge go2_leg_bridge.launch.py enable_motion:=true   # STANDS UP and walks on /cmd_vel
ros2 launch go2_leg_bridge go2_leg_bridge.launch.py fake:=true enable_motion:=true fake_call_log:=/tmp/calls.log   # dry run, no SDK
ros2 run go2_agx_ros2 safety_gate
ros2 run go2_agx_ros2 launch_gate --wait-topic T --timeout S      # or: --wait-tf PARENT CHILD --timeout S [--soft]
```

In a container, start the leg bridge with `docker run --stop-signal SIGINT`. Otherwise `docker stop` does not sit
the robot (§10).

## 3. Tests

```sh
go2_agx/ros2/test/run_test.sh            # jazzy and humble; or: run_test.sh humble
```

For each distro it runs stage `test` of `go2_agx/ros2/test/Dockerfile` (any host). Then, on an arm64 host only, it
runs stage `sdk` (the real Unitree SDK2, no robot). Both run with `--network none`. Output goes to
`go2_agx/ros2/test/out/<distro>/`: `logs/`, and `rosbridge_shapes.json`, which holds the first message of every
topic and every service response exactly as rosbridge delivered them.

What is in `go2_agx/ros2/test/`:

- **`Dockerfile`, stage `test`:** `ros:<distro>-ros-base` plus vision_msgs, tf2_ros, rosbridge_server and cv-bridge.
  It builds `nav_interfaces`, `atomic_move`, `go2_agx_ros2` and `go2_leg_bridge` (fake SDK only), clones
  Odin-perception @ `9bc24a0`, and runs `inside_test.sh`.
- **`Dockerfile`, stage `sdk`:** Unitree SDK2 @ `b7fec60`, then `go2_leg_bridge` with `-DGO2_LEG_BRIDGE_REQUIRE_SDK=ON`.
  It runs `sdk_smoke.sh`. Both stages build with `MAKEFLAGS=-j2`: the compiler runs out of memory in an 8 GB Docker
  VM with more.
- **`check_rosbridge.py`:** talks only through rosbridge `:9090`, as the supervisor does.
- **`check_legs_gate.py`:** the leg bridge (fake SDK), the safety gate and launch_gate, end to end.
- **`stubs/`:** a fake `:8750` (one person box, one ignored airplane box), a fake `:8740`, the ONS2 services with
  their real ROS 2 names and types, and a synthetic Odin1 (image, depth, odometry, TF, map, CameraInfo).

**Results, 28-29 Nov 2026, Jazzy and Humble, Docker arm64:**

| Test | Result |
|---|---|
| Unit tests (pytest) | 40 passed (31, plus 9 for the safety gate) |

**Follow, 11 Dec 2026.** The ROS 2 bridge now has the ROS 1 follow of 3 Dec (distances, follow-target mask, search
when lost, takeover check) and of 11 Dec (5 Hz tracking, turn lead, reference speed by distance and bearing; see
`go2_agx/README.md`). `test/test_follow.py` (11 tests, no ROS needed: `python3 -m pytest test/`) checks the pure
parts in `logic/follow.py`, that the copies in the ROS 1 bridge give the same numbers, and runs the ROS 1 follow loop
against stubbed ROS. The container test above was **not** re-run after this change.
| Perception end to end (`check_rosbridge.py`) | 27/27 |
| Leg bridge unit tests (gtest, fake SDK) | 13/13 |
| Legs and gates end to end (`check_legs_gate.py`) | 34/34 (19 on the leg bridge, 5 on launch_gate) |
| Real SDK smoke test | passed |

What the end-to-end tests saw:

- **Perception:**
  - YOLO: 3D detections from the synthetic image and depth (person, `class_id "0"`, z 2.00 m in `camera_link`).
  - `list` text in the ROS 1 format.
  - `go 1` called `/map_planner/plan` and published `/move_base_simple/goal` (mission `NAVIGATING`).
  - `follow 1` set dynamic mode, printed `> follow person: 2.4 m, +2 deg - walking` and published
    `/waypoint_manager/dynamic_goal`.
  - `stop` cancelled.
  - A Florence search for `person` gave `Sent to YOLO as F1`, `/florence/objects_3d`, the cloud event and `F1` in `list`.
  - `odin.pose.v1` = (1.0, 0.5, yaw 0.3) from `/odin1/odometry` plus TF.
  - The frame server's `X-Frame-Stamp-Ns` equals a `/yolo_detections` stamp.
- **Leg bridge:**
  - Stand-up in the right order, with the 1 s pauses.
  - `/cmd_vel` becomes `Move`, clamped to 0.625 / 0.875.
  - A stale `/cmd_vel` gives one `Move(0,0,0)`, 0.52-0.55 s after the last message (0.541 s Jazzy, 0.517 s Humble).
  - SIGINT or SIGTERM to the node gives StopMove + StandDown.
  - With `enable_motion:=false` there is no motion call at all.
- **Safety gate:**
  - Odometry, scan and TF were stopped in turn. Each time `/waypoint_manager/cancel` came 3.05-4.05 s after the
    last message (Jazzy 3.81 / 4.05 / 3.99 s, Humble 3.05 / 3.05 / 3.07 s). That is the 3 s rule plus the 1 Hz
    check, as in ROS 1.
  - It also sent `/neupan/stop`, set `/sru/cmd_vel_enable` false and published zero `/cmd_vel` at 20 Hz (20-21 per second).
  - The leg bridge got only `Move(0,0,0)`. The gate released when the stream came back.
- **Real SDK smoke:**
  - It builds on Humble (gcc 11.4) and Jazzy (gcc 13.3). `ldd` shows `/opt/unitree_robotics/lib/libddsc.so.0`.
  - The node starts on `lo` with `enable_motion:=false` and exits 0 on SIGINT.
  - This build found a real bug before the robot did: creating `SportClient` before `ChannelFactory::Init`
    segfaults inside the SDK. The client is now created in `Init()`.

## 4. What changes for clients (supervisor, sim, rosbridge)

### 4.1 Changes every client sees

- **Latched topics are `transient_local`** (reliable, depth 1): `/yolo/console`, `/yolo_class_names`,
  `/florence/result`, `/florence/objects_3d`, `/cloud_gateway/status`. rosbridge on ROS 2 matches the publisher's
  durability, so a rosbridge client still gets the last value when it subscribes (seen in the test).
- **Header** is `{"stamp": {"sec", "nanosec"}, "frame_id"}`: no `seq`, and `secs/nsecs` became `sec/nanosec`.
- **Quaternions** default to `w: 1.0` (ROS 1 messages showed `w: 0.0` for unset orientations).
- **rosbridge type names** are `pkg/msg/Type` and `pkg/srv/Type` (`pkg/Type` is also accepted).
- **Node names** are kept (`yolo_detector`, `yolo_cmd_bridge`, `florence_cmd_relay`, `cloud_publisher`).
  `/rosapi/nodes` lists them with a leading slash.
- **The `/cmd_vel` black box** names the publisher nodes of `/cmd_vel`. ROS 2 has no callerid per message.

### 4.2 Camera frame (important for the sim harness)

Detections are in the Odin1 **optical** frame: x right, y down, z forward. ROS 1 left the `header.frame_id` of
`/yolo_detections_3d` empty and every consumer assumed `camera_link`. ROS 2 writes it: `"frame_id": "camera_link"`
(parameter `camera_frame`).

On the real Go2, `camera_link` does **not** come from the Odin1 driver, which publishes only `odom`, `map`, `imu`,
`lidar` and `camera_0`. In ROS 1, Manifold's `tf_relay_node.py` (yolo_ros) publishes `odin1_base_link -> lidar_link ->
camera_link`. In ROS 2, the driver launch (`go2_agx/ros2/driver/odin1_headless.launch.py`) publishes the same two static
TFs. Without them YOLO and Florence objects get no map position, so `go N` and `go F1` cannot work.
`lidar_link -> camera_link` is translation (0.04354, -0.01748, -0.02099), rotation (x -0.5063, y 0.4978, z -0.4978,
w 0.5063) (recon `tf.jsonl`; measured on the Odin1 O1-N090100030, as in ROS 1). **The sim must publish the same two frames**
(`odin_sim_extras`), or set `camera_frame` to an optical frame that exists.

**Do not use ONS2's static `odin1_camera_link`.** The ROS 1 and ROS 2 bringups both publish it, as does upstream
`0a0b73a`. Its rotation (0.497, -0.499, 0.499, 0.504) is the **inverse** of the optical one: a point 2 m ahead on the
optical axis lands 2 m to the right of the robot (`test_geometry.py::test_ons2_odin1_camera_link_is_not_optical`).
Worth reporting upstream.

### 4.3 vision_msgs (the same in Humble 4.1.x and Jazzy 4.1.1)

| | ROS 1 (Noetic) | ROS 2 (Humble, Jazzy) |
|---|---|---|
| class | `results[0].id` (int) | `results[0].hypothesis.class_id` (**string**, `"56"`) |
| score | `results[0].score` | `results[0].hypothesis.score` |
| 2D centre | `bbox.center.x`, `.y` (Pose2D) | `bbox.center.position.x`, `.y` (Pose2D with `position` and `theta`) |
| 3D | `bbox.center.position`, `bbox.size` | same |
| other | `source_cloud` (empty PointCloud2) | removed; new `id` (string, empty) |

The supervisor's `parse_detections_3d` must read `int(res["hypothesis"]["class_id"])` and
`res["hypothesis"]["score"]` instead of `res["id"]` and `res["score"]`.

### 4.4 Messages as rosbridge delivers them (captured in the test)

`/yolo_detections_3d` (`vision_msgs/msg/Detection3DArray`; published only when not empty, as in ROS 1):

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

`/yolo_detections` (`vision_msgs/msg/Detection2DArray`): every frame, with the same `header.stamp` as the image and
the 3D message. `frame_id` is the image's, which the Odin1 driver leaves empty.

```json
{"header": {...}, "detections": [{"header": {...},
  "results": [{"hypothesis": {"class_id": "0", "score": 0.88}, "pose": {...}}],
  "bbox": {"center": {"position": {"x": 800.0, "y": 700.0}, "theta": 0.0}, "size_x": 200.0, "size_y": 800.0},
  "id": ""}]}
```

`/yolo_class_names` (`std_msgs/msg/String`, latched, unchanged): `{"data": "{\"0\": \"person\", \"56\": \"chair\", ...}"}`

`/yolo/console` (`std_msgs/msg/String`, latched): `{"data": "<text>"}` with **unchanged text**, for example:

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

Only the part after `--- their yolo console ---` differs, and the supervisor stops parsing there. Follow lines are
unchanged: `> follow person: 2.4 m, +2 deg - walking`.

`/florence/result` (`std_msgs/msg/String`, latched, unchanged): first `{"data": "> person\nworking ..."}`, then

```json
{"data": "> person\nFound 1 \"person\" ...\nDistances (lidar, 0.1 s from the photo):\n  #1 person 1          2.00 m  ahead\nSent to YOLO as F1 ('list', 'go F1'). Not wanted? 'clean'.\nYOLO also knows 'person' (its own numbers are in 'list' too)."}
```

`/florence/objects_3d` (`std_msgs/msg/String`, latched, unchanged JSON; `n` is an integer; camera frame). After `clean`
it is `{"cleared": true, "objects": []}`.

```json
{"data": "{\"phrase\": \"person\", \"seq\": 1, \"stamp\": 1795900557.661133, \"frame\": \"camera_link\", \"objects\": [{\"n\": 1, \"name\": \"person 1\", \"label\": \"person\", \"x\": -0.049, \"y\": 0.071, \"z\": 2.0, \"dist\": 2.0006, \"direction\": \"ahead\"}]}"}
```

`/cloud_gateway/telemetry` (`std_msgs/msg/String`, unchanged envelope; `robot_id` comes from the config, here the
sim's). The pose is still the **sensor** (`odin1_base_link`), not `base_link`.

```json
{"data": "{\"schema_version\":\"1.0.0\",\"message_id\":\"8db9...\",\"timestamp\":\"2026-11-28T21:15:53.005Z\",\"source\":\"odin_cloud_publisher\",\"robot_id\":\"unitree-go2-sim-000\",\"env\":\"dev\",\"fleet\":\"madeira-lab\",\"payload\":{\"kind\":\"odin.pose.v1\",\"seq\":16,\"t_robot\":1795900553.006,\"map\":\"sim_test\",\"relocalized\":true,\"speed\":0.2,\"x\":1.0,\"y\":0.5,\"yaw\":0.3,\"tf_age_ms\":0.0}}"}
```

Its `odin.detections.yolo.v1` payload:

```json
{"kind":"odin.detections.yolo.v1","seq":..,"t_robot":..,"image_stamp":..,"objects":[{"class":"person","confidence":0.88,"distance_m":2.0,"bearing_deg":-1.4,"map_x":2.93,"map_y":1.2}]}
```

`/cloud_gateway/status` (`std_msgs/msg/String`, latched, unchanged) payload:

```json
{"kind":"odin.status.v1","seq":1,"t_robot":..,
 "map":{"name":"sim_test","resolution_m":0.05,"origin":{"x":-1.0,"y":-0.5,"yaw":0.0},"width":40,"height":20,"sha256":"...","reloc_map":null,"s3_key":null},
 "nav":{"state":"IDLE","mission_id":"","waypoint_idx":0,"total_waypoints":0,"goal":null,"distance_to_target_m":0.0,"progress_percent":0.0,"linear_vel":0.0,"angular_vel":0.0},
 "stack":{"inputs":{"odometry":0.07,"tf_map":0.0,"yolo":0.13,"nav_status":0.2,"florence":null},"yolo_hz":0.2}}
```

`/cloud_gateway/events`: `odin.detections.florence.v1`, unchanged.

`/waypoint_manager/status` (`nav_interfaces/msg/MissionStatus`, the same fields as ROS 1, `state` is text):

```json
{"state": "IDLE", "mission_id": "", "current_waypoint_idx": 0, "total_waypoints": 0, "current_target": {"position": {...}, "orientation": {..., "w": 1.0}}, "dwell_remaining_sec": 0.0, "progress_percent": 0.0, "distance_to_target_m": 0.0, "linear_vel": 0.0, "angular_vel": 0.0}
```

### 4.5 Services (checked in our fork `origin/dev` and in upstream `0a0b73a`)

| Service | Type | Request | Response |
|---|---|---|---|
| `/map_planner/plan` | `nav_interfaces/srv/PlanPath` | `{"goal": PoseStamped, "shadow_only": bool}` | `{"success": bool, "message": str, "path": nav_msgs/Path}` |
| `/atomic_move/turn` | `atomic_move/srv/Turn` | `{"angle": float32}` (degrees, + = left, relative) | `{"success": bool, "message": str}` |
| `/waypoint_manager/cancel` | `std_srvs/srv/Trigger` | `{}` | `{"success": bool, "message": str}` |
| `/waypoint_manager/set_dynamic_mode` | `std_srvs/srv/SetBool` | `{"data": bool}` | `{"success": bool, "message": str}` |
| `/waypoint_manager/start_mission` | `nav_interfaces/srv/StartMission` | `{"waypoints": [{"x","y","yaw","dwell_sec","name"}], "loop": bool, "temporary": bool}` | `{"success", "message", "mission_id"}` |

Over rosbridge: `{"op": "call_service", "service": "/map_planner/plan", "args": {...}, "id": "c1"}` returns
`{"op": "service_response", "service": "/map_planner/plan", "values": {"success": true, "message": "ok", "path": {"header": {...}, "poses": [...]}}, "result": true, "id": "c1"}`.

- **Interfaces:** the `.srv`/`.msg` files of `PlanPath`, `StartMission`, `MissionStatus`, `Waypoint` and `Turn` are
  identical in ROS 1 and ROS 2, in our fork and upstream. Upstream changed no interface since our fork point.
- **Names:** `map_planner` serves `~/plan` (node `map_planner`, so `/map_planner/plan`). `atomic_move` serves `~/turn`
  (`/atomic_move/turn`). `mission_manager` uses absolute `/waypoint_manager/*` names.
- **Dynamic mode only:** `/waypoint_manager/set_dynamic_mode`, `/waypoint_manager/dynamic_goal` and
  `/waypoint_manager/follow_search` exist only with `enable_dynamic_mode: true`, and not with the SRU local planner.
- **Upstream `0a0b73a` changed behaviour, not names:** `atomic_move` turn tolerance 20 -> 5 degrees and a stop group
  (`/neupan/stop` aborts a turn faster), `use_sim_time` launch arguments, replan and safety changes in
  map_planner/mission_manager, and a new `sru_nav` package.

## 5. Differences from ROS 1

**Not ported:**

- **THEIR `object_query_node` console** (ROS 1 `yolo_ros`, typed into through tmux by `list` and bare words) is not in
  the ROS 2 stack. The answer keeps the `--- their yolo console ---` separator, followed by one explanatory line.
  `their_console_tmux:=<session:window>` brings back the old typing if such a node exists.
- **`auto_nav_mode`** of the detector (a demo that published `/cmd_vel` from detections): motion does not belong in
  the perception node, and it was off on the robot.
- **`transform_to_target_frame`** of the detector: defined, but never used for the published messages.
- **AWS upload:** `cloud_publisher.py` had none (the Pulse `cloud_gateway` forwards the strings) and neither does
  `cloud_status`. Nothing leaves the machine unless that separate gateway runs.
- **The ROS 1 frame server** (`ros1_odin_node`): replaced by Odin-perception's own ROS 2 adapter (§6).

**Behaves differently, on purpose:**

- **Three ROS 1 bugs fixed in `yolo_cmd_bridge`:**
  - `stop` is never queued behind a command that is still planning, and that command then starts no motion.
  - `follow N` while already following replaces the old follow loop. ROS 1 ran two at once.
  - A single `go N` or `go F1` ends follow mode first, as the several-stops `go` already did.
- **Command errors:** an exception while handling a `/yolo/command` is answered on `/yolo/console`
  (`> cmd\nError: ...`), instead of dying silently in its thread.
- **Node crashes:** an unexpected error ends the node with a traceback and exit code 1, so the launch file restarts it.
- **`send` with no number** on `/florence/command` answers with the usage instead of failing silently.
- **Depth size mismatch:** the detector skips 3D (with a warning) when the depth image size differs from the colour
  image, instead of reading clipped pixels.
- **Map name:** it is no longer a global parameter (ROS 1 `/map_planner/map_file_name`). `cloud_status` reads
  `map_name`, then `$ONS2_MAP`, then `yaml_filename` of `/map_server`, retried every 5 s while unknown.

## 6. Frame server `:8730`

Manifold Odin-perception (Apache-2.0, commit `9bc24a0`) already has a working ROS 2 node, so we did not write one:
`inspection_perception/adapters/ros2_capture.py`.

- **How it works:** its frame source is `capture/ros_odin_node.py` (rclpy, BEST_EFFORT, depth 1). `POST /annotate`
  publishes `/inspection/annotated/compressed`.
- **Same HTTP API as the ROS 1 node:** `GET /latest.jpg` (headers `X-Frame-Seq`, `X-Frame-Stamp-Ns`, `X-Frame-Id`,
  `X-Frame-Topic`, `X-Frame-Encoding`, `X-Frame-Age-Ms`), `GET /meta.json`, `GET /healthz`, `POST /annotate`.

Run it like this. `frame_server:=true` in the launch file does exactly the same:

```sh
cd /opt/odin-perception && PYTHONPATH=. python3 -m inspection_perception.adapters.ros2_capture \
    --raw-topic /odin1/image/undistorted --prefer raw --long-side 0 --host 0.0.0.0 --port 8730
```

Two traps:

- **There is no `--serve` flag:** it always serves. The ROS 1 node needs `--serve`.
- **Keep `--long-side 0`:** the default 768 shrinks the frame. Florence-2 boxes then no longer match the 1600x1296
  depth image, and the relay answers "depth ... does not match the photo".

Tested: `meta.json` returns `{"has_frame": true, "width": 1600, "height": 1296, "topic": "raw", ...}`, and `stats`
now also has an `annotate` part. Our annotation patch (`go2_agx/patches/odin-perception-annotation-boxes.patch`) is
not applied to this adapter yet.

## 7. Leg bridge (`go2_leg_bridge`)

### 7.1 Why a small rclcpp node on Unitree SDK2, not `unitree_ros2`

Sources read: `unitreerobotics/unitree_sdk2` @ `b7fec60` (README, CMake, `sport_client.hpp`, `sport_api.hpp`,
`thirdparty/include/dds/version.h`) and `unitreerobotics/unitree_ros2` @ `668d1ec` (README, `setup.sh`, examples).

- **SDK2** ships `libunitree_sdk2.a` for aarch64 and x86_64, plus its own CycloneDDS **0.10.2** (`libddsc.so.0`,
  `libddscxx.so.0`). `SportClient` has exactly the calls ROS 1 used (`StandUp`, `BalanceStand`, `FreeWalk`,
  `FreeAvoid`, `ClassicWalk`, `Move`, `StopMove`, `StandDown`), with return codes.
- **`unitree_ros2` has no SportClient node.** You publish `unitree_api/msg/Request` (api_id 1008 = Move, JSON
  parameters), and the **whole ROS 2 process must run on `rmw_cyclonedds_cpp`**, with `CYCLONEDDS_URI` bound to the
  robot NIC (its `setup.sh`). Our stack (ONS2, Pulse, `fastdds_udp.xml`) runs on Fast DDS. Moving the graph to Cyclone,
  or mixing RMWs in one domain, is a bigger and riskier change. We would also re-implement the RPC and return-code
  handling that SportClient already does.
- **So the ROS 1 design is kept, with ROS 2 on the outside.** ROS 2 (default Fast DDS, any `ROS_DOMAIN_ID`) and the
  SDK's own CycloneDDS (domain 0, robot NIC) are two separate DDS stacks in one process, as roscpp and SDK2 were in
  ROS 1. Use a `ROS_DOMAIN_ID` other than 0, so Fast DDS does not discover the Go2's internal participants.
- **Library clash, handled.** A ROS install with `rmw_cyclonedds_cpp` has its own `libddsc.so.0` (0.10.5) on
  `LD_LIBRARY_PATH`. The node is linked with `DT_RPATH` set to the SDK library folder (`--disable-new-dtags`), which
  wins over `LD_LIBRARY_PATH`. `ldd` shows the SDK's libraries on both distros. The node also starts and stops with
  `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` (ROS and the SDK then share the SDK's 0.10.2), but that is not the
  supported setup.
- **Testable without a robot.** SDK calls sit behind a small interface (`include/go2_leg_bridge/sport_api.hpp`). The
  logic (`bridge_core.cpp`, no ROS) is unit-tested with `FakeSportApi`, which records every call.

### 7.2 Behaviour, ROS 1 vs ROS 2

| | ROS 1 `unitree_vel_controller` | ROS 2 `go2_leg_bridge` |
|---|---|---|
| Node | `vel_to_sdk`, respawn after 3 s | Same name, same respawn (`respawn:=false` turns it off). A respawn stands up again |
| Opt-in | `ons2_start.sh --with-bridge` started it at all | `enable_motion:=true`. The default **false** connects and publishes the state, but never stands, moves or sits |
| Start | SDK init, StandUp, 1 s, BalanceStand, 1 s, FreeWalk, FreeAvoid(false) | Same order and pauses (`stand_on_start`, `free_walk`, `free_avoid`, `settle_sec`) |
| `/cmd_vel` | `Move(linear.x, linear.y, angular.z)`, no limit | The same, clamped per axis: `max_linear_vel` 0.625 (vx, vy), `max_angular_vel` 0.875 (= `robots/go2/robot.yaml` bridge.common = NeuPAN `max_speed`). Non-finite values give zero. Best-effort subscription, depth 1, so both reliable and best-effort publishers match |
| Stale `/cmd_vel` | Nothing (it relied on the planner and the Go2 firmware) | After `cmd_vel_timeout` (0.5 s, the profile value): `Move(0,0,0)` once, retried every 50 ms until the SDK returns 0 |
| Stop | The SIGINT/SIGTERM handler called StopMove + StandDown inside the signal handler | rclcpp's handler ends spin, then StopMove + StandDown run from main (`sit_on_stop`). launch waits 30 s before sending SIGTERM. In Docker use `--stop-signal SIGINT` (§10) |
| Extras | `/unitree/classic_walk_mode` (SetBool), `/unitree/sport_mode_state` (Float32MultiArray, 19 values) | Same names, same layout |
| Network interface | `UNITREE_NETWORK_INTERFACE`, then 192.168.123.x, eth0, eth10 | The same (`network_interface:=auto`) |
| SDK RPC timeout | 10 s | 10 s (`sdk_timeout_sec`) |

**Not proven yet** (after the first robot run, §10): walking at a real speed (0.2 m/s, the 0.625 clamp), what the
Go2 does when `Move` stops arriving because the node crashed, StandDown from a walk, and the safety gate against the
real Odin1 driver's QoS and rates.

## 8. Safety gate and launch gate

**`safety_gate`** (node `ons2_safety_gate`) uses the same rule as ROS 1. The rule itself is in `logic/safety_gate.py`.

- **It watches** odometry (`/odin1/odometry`), `/scan` (at least 5 ranges in (0.05, 30) m) and the TF `map -> base_link`.
- **It trips** when any of them is quiet for more than 3 s, after a 10 s start-up grace (`ONS2_SAFETY_STARTUP_GRACE_SEC`
  or `startup_grace_sec`). It checks once a second, so a trip comes 3-4 s after the last message.
- **Once per trip it:**
  - publishes `/neupan/stop` (Empty, reliable, depth 1, as mission_manager does);
  - sets `/sru/cmd_vel_enable` false (transient_local, the ROS 1 latch);
  - calls `/waypoint_manager/cancel` (Trigger, asynchronous; it warns if the service is missing);
  - publishes zero `/cmd_vel` at 20 Hz until all three streams are back.
- **Topic names are parameters.** ROS 1 read the stop and enable topics from `/mission_manager/*`, and ROS 2 has no
  global parameters.
- **Run only one gate.** Upstream `ros2_ws/scripts/node_health_monitor.py` has a similar gate built in: run one or the
  other, not both.

**`launch_gate`** prints the same texts (`topic-ready`, `tf-ready`, `...-timeout`) and returns the same exit codes
(0 / 1 / 2) as ROS 1, so the start scripts' `ons2_wait_for` greps keep working.

## 9. Moving the real Go2 to ROS 2

Branch `feat/go2-agx-ros2`, based on `dev` at `046ba22` (which includes the ECR scripts and `walk_monitor.py`,
`23210ea`..`046ba22`). The starting point is the ROS 1 stack described in the stack guide of 27 Nov 2026
(`go2_agx/README.md`, `go2_agx/cloud/README.md`). That stack passed `test_stack.sh all` 42/42 and the `go F1` walk.

Decision (owner, 28 Nov 2026): move everything to ROS 2, our own code included, unless something cannot be moved.

### Why the OS does not change

- **The Odin1** is a USB device with Manifold firmware. There is no ROS on it.
- **The ROS version is set by the driver on the Jetson.** Manifold's `odin_ros_driver` supports ROS 2 Humble on
  Ubuntu 22.04, and our fork already has it at `ros2_ws/src/odin_ros_driver`.
- **The Jetson runs JetPack 6 (L4T r36.4),** which is Ubuntu 22.04, the base for Humble. ROS 1 is there only because
  we built the images on `ros:noetic-ros-base`.
- **Target:** ROS 2 Humble on the robot. The cloud sim (dm-voice_robot_demo `docs/GO2_SIM.md`) runs Jazzy, so all
  our code must build and pass its tests on both.

### Status per part

| Part today (ROS 1, where) | ROS 2 | Status |
|---|---|---|
| ROS master `start_odin_remote.sh`, roscore :11311 (`go2_agx/go2/`) | None: DDS discovery. One `ROS_DOMAIN_ID` and `fastdds_udp.xml`, shared with Pulse | To do |
| Odin1 driver: `odin-agx`, `Dockerfile.driver` on Noetic (`go2_agx/agx/docker/`) | `ros2_ws/src/odin_ros_driver` (Manifold, Humble): image, headless launch and start script in `go2_agx/ros2/driver/` | **Runs on the Go2** (30 Nov, §10): same topics, rates and depth image as ROS 1 |
| `cam` stream :8080, `depth` (`odin_depth.launch`) (`go2_agx/agx/`) | ROS 2 node and launch, same topic names (`/odin1/depth_img_competetion` keeps its typo) | To do |
| Frame server :8730: Odin-perception `ros1_odin_node` plus our patch | Odin-perception's ROS 2 adapter (§6) | Works in Docker on both distros (28 Nov). Our annotation patch is not applied yet |
| YOLO node, `yolo_cmd_bridge`, Florence relay, `cloud_publisher` (`/cloud_gateway/*`) | `go2_agx_ros2` (§1) | Ported and Docker-tested (§3). **On the real Odin1** (30 Nov, §10): `list`, YOLO 3D, Florence, cloud messages. Not in Isaac yet. `cloud_status` output not yet checked against the JSON schemas in `go2_agx/cloud/schemas` |
| `yolosvc` :8750, `florence` :8740: `odin-gpu`, `go2_agx/agx/docker/Dockerfile.gpu` | **Unchanged**: plain HTTP, no ROS | Nothing to do |
| ONS2: `map_planner`, NeuPAN, `mission_manager`, `sliding_map`, `pc_to_scan`, `atomic_move` (`ros_ws/src`) | `ros2_ws/src` (upstream ROS 2) | **Builds on Humble aarch64** (28 Nov: all 12 packages of `ros2_ws`, Odin1 driver `f51051f` included, in `ros:humble-ros-base` arm64; two fixes in `2048fba`). Not yet run on the Orin. Build with `MAKEFLAGS=-j1` or `-j2`: the compiler runs out of memory at 8 GB with more |
| Legs: `unitree_control` / `vel_to_sdk` | `go2_leg_bridge` (§7) | Ported and Docker-tested. **First run on the real Go2 on 30 Nov** (§10). Open: walking above 0.1 m/s, `kill -9` while walking |
| Safety gate | `safety_gate` (§8) | Ported and Docker-tested. Not on the robot yet. The start scripts do not start it yet (ROS 1 ran it from the health window) |
| `launch_gate.py`, `go2_body_marker.py`, `yolo_debug_compress.py` (`ros_ws/scripts/`, `scripts/`) | ROS 2 ports | `launch_gate`: ported. The other two: to do |
| Foxglove bridge :8765, rosbridge :9090 (`ons2-go2`) | `foxglove_bridge`, `rosbridge_server`, same ports | To do. The supervisor already handles a ROS 2 rosbridge (`--ros 2`, dm-voice_robot_demo) |
| `odin-bridge` (`ros1_bridge:go2`, not in the repo) | Removed: Pulse (`ardia-pulse-go2-odin`) is already ROS 2 and subscribes directly | To remove |
| `ons2_start.sh`, `ons2_go2_agx.sh`: tmux, gates, `--with-*` flags (`go2_agx/go2/`, `scripts/`) | One ROS 2 launch per layer, same flags. `--with-bridge` stays opt-in | To do |
| `test_stack.sh`, `walk_monitor.py`, `install.sh`, `build_images.sh`, `push/pull_images.sh` (`go2_agx/`) | ROS 2 checks (`ros2 topic` / `ros2 service`): the same 42 checks in the same order | To do |
| Images `ons2:go2`, `odin-yolo:0144`, `odin-drv:0144`, base `odin-nav:drv0144` (`docker/`, `go2_agx/`) | Humble images on L4T r36.4, arm64. ECR `go2-demo:*-2.0.0` | To do |

**Contracts that must not change:** topic names and types, the `/yolo/command` and `/yolo/console` texts, the
`/florence/objects_3d` JSON, the service names (`/waypoint_manager/cancel`, `/map_planner/plan`, `/atomic_move/turn`)
and the `odin.*.v1` cloud messages. The supervisor's assumptions are listed in dm-voice_robot_demo
`docs/GO2_SUPERVISOR.md` §9. Checked on 28 Nov (§4):

- `MissionStatus.state` stays text (the same .msg in ROS 1 and ROS 2).
- `Detection3D` `results[].hypothesis.class_id` is the YOLO class number as text, with `score` beside it.
- The box centre is in the camera frame (`header.frame_id` `camera_link`).

### Order

1. **Sim first, no robot.** Run the stack on Jazzy against Isaac (dm-voice_robot_demo `feat/go2-sim-isaac`). Do
   `list`, `go N`, `follow N`, `go F1` and the cloud messages there.
2. **Build on the Orin, legs off.** Humble images, Odin1 driver, relocalization, perception, ONS2. Run `test_stack.sh`
   in its ROS 2 form; the target is the same 42 checks.
3. **Leg bridge on the stand, remote in hand.** Stand, walk on `/cmd_vel`, sit, the timeout zero, and a safety gate
   cut (unplug the lidar topic) that stops the robot.
4. **The 27 Nov walk again:** `go F1` to `COMPLETED`, with the cloud link (Pulse direct, no `odin-bridge`).
5. **Human QA, then `dev`.** No promotion before QA.

### Rollback

The ROS 1 release stays as it is: ECR `go2-demo:ons2-1.0.0`, `yolo-1.0.0`, `gpu-1.0.0`, plus `ros1_bridge:go2`. The
ROS 2 images get new tags (`*-2.0.0`) and never overwrite these: `push_images.sh` already refuses an existing tag.
Going back means stopping the ROS 2 containers and running the ROS 1 start scripts. Keep both sets of images on the
Go2 until step 5 has passed.

### Open questions

- **Does ONS2 run on the Orin?** It builds on Humble aarch64 (28 Nov). Still open: does it **run** on the Orin with
  the real Odin1 (L4T image, USB, relocalization)?
- **One DDS domain for Pulse and our nodes:** which domain ID, and which Fast DDS profile (`fastdds_udp.xml` today).
- **Security, unchanged from the guide:** rosbridge, Foxglove and the camera ports have no login. ROS 2 makes SROS2
  easy to add later, but that is not part of this move.
- Answered: the leg bridge is a small rclcpp node on SDK2 (`go2_leg_bridge`) rather than `unitree_ros2` (§7.1).
  What is still open for it is in §10.

## 10. On the robot

### Odin1 driver and perception on the real sensor, 30 Nov 2026

Legs off, robot lying down, ROS 1 stack stopped. The driver from `go2_agx/ros2/driver/`, our nodes from the test image
(`--ipc host`, DDS domain 42), and the YOLO / Florence-2 services in `odin-gpu` as in ROS 1. Two stand-in static TFs for what
the ONS2 bringup publishes (`imu -> odin1_base_link -> base_link`), since ONS2 did not run.

- **Driver:** relocalized on the restaurant map. `/odin1/odometry`, the images and the clouds at 10 Hz, the IMU at 400 Hz,
  the depth image 1600x1296 at about 9 Hz. Stamps 0-30 ms behind the Jetson clock (`use_host_ros_time: 1`). All
  publishers are reliable; our best-effort subscribers match them.
- **Perception:** YOLO saw a chair (0.92) at 2.40 m, 3D detections at 10 Hz; `list` in the ROS 1 format. Florence `chair`:
  2.42 m (depth 0.1 s from the photo), `F1` in `list`, `/florence/objects_3d` and the cloud event. `cloud_status`: pose at
  2 Hz with `relocalized: true`, YOLO with a map position, status with the real identity. Frame server `:8730`: 1600x1296.
- **Found, and handled by `start_odin_ros2.sh` / the driver launch (§2):** the ignored `config_file`, the missing
  `camera_link`, `--ipc host` for the depth image, and the retry after "Open device failed".
- **Not tested:** ONS2 navigation on ROS 2 (so `go`, `follow` and the safety gate), the camera stream `:8080`.

### Leg bridge: first run, 30 Nov 2026

Go2 Orin NX, Humble, SDK2 `b7fec60`, real SDK image. Legs only, with the ROS 1 stack stopped. Steps 1 and 2 passed,
step 3 only in part, steps 4 and 5 were not done.

- **Step 1 passed:** the SDK connects, `/unitree/sport_mode_state` runs at about 300 Hz, and `enable_motion:=false`
  ignores `/cmd_vel`.
- **Step 2 passed with SIGINT** (StopMove + StandDown, the robot sits). **`docker stop` (SIGTERM) does not sit the
  robot:** `ros2 launch` running as the container's PID 1 ignores SIGTERM on Humble. Start the container with
  `--stop-signal SIGINT`. (SIGTERM sent to the node itself works: §3.)
- **Step 3 in part:** `/cmd_vel` reaches `Move`, and the stale-`/cmd_vel` zero came 0.53 s after the last message.
  At 0.1 m/s the Go2 does not step (too slow). 0.2 m/s and the 0.625 clamp were not tried.
- **Step 4:** a crash respawns the node and the robot stands up again. `kill -9` while walking was not tested.
- **Steps 5 and 6:** not done. The Odin1 ROS 2 driver was not run on the Go2.
- **Sport state layout:** field 0 is the error code (1001 = lying down, 100 = standing), not the mode. Foot force reads
  0 in this message.

### The checklist

Do it on the stand first (legs off the ground) with the remote in hand, then on a clear floor. Stop at the first
surprise.

**Before you start.**

- **Build on the Orin (Humble):** install Unitree SDK2 at `b7fec60` in `/opt/unitree_robotics` (as stage `sdk` of
  `go2_agx/ros2/test/Dockerfile` does), then run
  `MAKEFLAGS=-j2 colcon build --packages-select go2_leg_bridge go2_agx_ros2 --cmake-args -DGO2_LEG_BRIDGE_REQUIRE_SDK=ON`.
- **Stop the ROS 1 stack:** keep the ROS 1 `ons2-go2` stack stopped, because two bridges must never drive the legs.
- **DDS:** use the default RMW (Fast DDS) and a `ROS_DOMAIN_ID` other than 0. The Go2's own DDS is domain 0.

1. **Connect, no motion** (robot lying down or on the stand): `ros2 launch go2_leg_bridge go2_leg_bridge.launch.py`
   (`enable_motion` defaults to false).
   - **Watch:** the logs `Unitree SDK2 on network interface eth0` (or the 192.168.123.x interface; set
     `network_interface:=` if wrong) and `vel_to_sdk ready (enable_motion=false`, and `ros2 topic hz
     /unitree/sport_mode_state` at about the SDK rate with sensible values (mode, foot forces).
   - Publish a `/cmd_vel`: the robot must not move. Ctrl+C: nothing happens.
2. **Stand, on the stand:** add `enable_motion:=true`.
   - **Watch:** StandUp, BalanceStand, `Switched to AI Walk mode`, `Disabled Unitree obstacle avoidance`.
   - Ctrl+C gives StopMove + StandDown, and the robot sits. Repeat with `kill -TERM <pid>`.
3. **Walk on the stand:** `ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"`. The legs step.
   - Stop the publisher with Ctrl+C. **Watch:** the log `/cmd_vel stale for 0.5x s -> Move(0, 0, 0)`, and the legs
     stop within about 0.6 s.
   - Send `{linear: {x: 2.0}}` and check in `ros2 topic echo /unitree/sport_mode_state` that the velocity stays at or
     below 0.625.
4. **The question ROS 1 never answered:** after a crash (`kill -9 <pid>`, robot on the stand, walking at 0.2 m/s), does
   the Go2 stop by itself, and after how long? Write down the time.
   - ROS 1 relied on this, and our node cannot help when it is dead.
   - The launch respawns after 3 s (as ROS 1), and a respawn **stands up again**.
5. **Safety gate:** with the Odin1 driver, ONS2 and the bridge running, start `ros2 run go2_agx_ros2 safety_gate`.
   Run only one gate: do not also run upstream `ros2_ws/scripts/node_health_monitor.py`.
   - Walk on the stand with a mission, then stop the Odin1 driver (or `docker stop` it).
   - **Watch, within about 4 s:** the gate log `Stream loss (odom_stale,...)`, the mission `CANCELLED`, and the legs stop.
   - Restart the driver: `Streams recovered`.
6. **Floor:** repeat 3 and 5 at low speed on a clear floor, then the 27 Nov `go F1` walk (step 4 of the order in §9).

**Watch throughout:**

- The remote's own stop works while the bridge runs.
- No `Move failed` warnings.
- SDK calls that hang: the SDK timeout is 10 s, as in ROS 1, so a hung call stalls the bridge for that long.
