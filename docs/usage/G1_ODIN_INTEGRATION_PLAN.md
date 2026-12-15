# Unitree G1 + Odin1 on ONS2: implementation plan (rev 4)

Status: plan, revised after two review passes against Odin-Nav-Stack2 (ONS2, `origin/dev`), `dm-voice_robot_demo` and `ardia-robotics` (`origin/dev`, SONIC pinned at 7af6da1), plus a **read-only survey of the real G1 (section 1c, 2026-12-07)**. Nothing here has been run as a navigation test on a G1; the Odin1 is not installed yet. Evidence tags: **[read]** seen in code/docs by a reviewer, **[inferred]**, **[verify]** needs a spike or a vendor document. The reviews are model-generated reads of the code; one test run was done (`test_g1_supervisor.py`, 40 passed).

## 0. Decisions taken

1. **ONS2 for the G1 runs on ROS 2 (Humble, Docker, JetPack 6).**
2. **Demo mode only for now:** the ardia Pulse runtime is not running next to SONIC (as for the Go2). Ardia mode (Pulse coexisting) is deferred but must stay cheap to add.
3. **SONIC is started with `--input-type zmq_manager`** (accepted). Consequence found in review 2: the **physical Unitree remote no longer works** (section 3, D11); an e-stop approach must be chosen.
4. **Operation:** G1 and Go2 are driven from two browsers on one PC or from two PCs on the same network (section 9).

**Ardia-mode compatibility rules (design now, build later)**
1. Bridge core is ROS-free and transport-agnostic (`VelocityCommand → SONIC planner frame`, heading state, mode/speed mapping, arm/stale/IDLE gating). Transports are thin: demo = ZMQ publisher inside the demo's SONIC process group; later = a `TwistInputCommand` handler in `g1_control_adapter` calling the same core.
2. One shared golden-bytes test of the SONIC wire frame (section 3, D4). The ardia adapter's msgpack serializer must be fixed against it when ardia mode is built.
3. Same control semantics as ardia: source = POLICY (a human may override), explicit arm (no auto-start on first message), freshness timeout, explicit IDLE on stale/hold, nav cancel never maps to SONIC `stop`.
4. One owner of :5556 by configuration (transport chooses bind or connect; do not use 5557 = `g1_debug`).
5. Core package `g1_sonic_nav_bridge` (not `g1_cmd_vel_bridge`, which exists as legacy on `origin/codex/ardia-ops-compose-arm`); node wrapper separate from the core.
6. No demo-only paths (pty keys, motion-server internals) inside the core.

## 1. What the reviews changed

### 1a. Rev 1 → rev 2 (first review)

| Rev 1 said | Evidence |
|---|---|
| ROS 2 Jazzy | Odin driver recommends **Humble/Ubuntu 22.04**; JP6 = 22.04; ardia and the Go2 ROS 2 port are Humble. Jazzy hardcoded in `ons2_lib.sh:59,62`, `ons2_sw01.sh:38`, `ons2_sw01_mapless.sh:32`, `ons2_sw01_stop.sh:13`, `ros2_ws/scripts/sru/start_sru_ros2.sh:9`. |
| `go2_leg_bridge` only on Go2 branches | Merged into `dev` (PR #1); base work on `origin/dev`. |
| Adapter already serializes SONIC frames | Adapter writes msgpack (30 B / 429 B); SONIC drops anything shorter than the 1280-byte header. A ported header parser rejects the adapter frame and accepts a correct one. |
| Direction = atan2(vy,vx) in body frame; SONIC quantizes velocity | Planner frame, absolute facing, continuous on the ZMQ `planner` path; quantization only on `navigate_cmd`/gamepad paths. Drop `ros2` input and LocoClient (SONIC calls `ReleaseMode`). |
| Demo has a `nav.*` rosbridge adapter | No `nav.*`; Go2 flow is IoT `voice_demo.go2.*` → `go2_supervisor.py` → local rosbridge → ONS2. |
| FoV 120° | Repo documents ~90° (±45° scan); 120° is a retailer figure. |
| `supports_strafe`, `mission:`, `bridge.common.max_*` configure behaviour | Not consumed in ROS 2; `bridge_launch_arguments` forwards only `cmd_vel_topic`. `range_max` and scan angles are hardcoded; sensor mount is yaw-only. |

### 1b. Rev 2 → rev 3 (verification pass)

| # | Finding | Evidence | Plan impact |
|---|---|---|---|
| 1 | **`zmq_manager` has no physical remote** (Start/Select/D-pad/sticks forwarded only to Gamepad/InterfaceManager/GamepadManager). Remote damping at firmware level after `ReleaseMode` is unverified | `g1_deploy_onnx_ref.cpp:3425-3450`; demo docs "`zmq` = app-only, no remote" (`G1_DEMOS.md:219`) | New decision D11 (e-stop); mapping by remote (D8) replaced |
| 2 | SONIC `stop`/`o`: damping command then **process exits**; re-arm = relaunch + 3 s INIT ramp + `start`. A 5 s planner-init timeout also ends in stop | `g1_deploy_onnx_ref.cpp:2685-2715, 4448-4462`; `zmq_manager.hpp:489-505` | Nav arm/disarm = walking vs IDLE, never `start`/`stop` |
| 3 | Every `command` message overwrites `planner`. The demo's `sonic_motion_server.py` heartbeat sends `planner=0` every 10 frames (~5 Hz); a nav `planner=1` would flip-flop modes (safety reset each time, up to 5 s wait, then stop) | `zmq_manager.hpp:244-280, 760`; `sonic_motion_server.py:107-163` | Exactly one `command` sender; heartbeat gated while nav is armed |
| 4 | Under `zmq_manager`: `#`/`@` have no handler, "Switched to: GAMEPAD/ZMQ" never printed, `]`/Enter/`n p t r` only in STREAMED mode, `Controller.streaming` goes stale, Remote button breaks; `control()` works today only by accident of the heartbeat | `g1_supervisor.py:540-565, 590, 648, 665, 710, 745`; `zmq_manager.hpp:168-226` | Concrete Controller rework (section 8) |
| 5 | Speeds: official SLOW_WALK 0.2–0.8 (docs), Pico uses 0.1–0.6; WALK 0.8–1.5; lateral ≤0.4. `atomic_move linear_min_vel` 0.15 is below the documented floor | `gamepad.md:104`, `keyboard.md:143`, `pico_manager_thread_server.py:1814-1821` | SLOW_WALK only, floor 0.2, cap ~0.4–0.5 |
| 6 | Heading: perp(f) = (−fy, fx); rotate `cmd_vel` by **measured** heading (odom yaw − yaw at start); re-zero ψ whenever the planner re-initialises (every STREAMED→PLANNER switch), not only at `start`. Never send zero `facing`. Never send `vr_*` fields (enables VR upper-body control) | `zmq_manager.hpp:532, 610-611, 1127-1140`; `zmq_endpoint_interface.hpp:298-300` | D4 spec |
| 7 | Sim WALK anomaly: mode-index theory **refuted**; likelier a pinned MuJoCo ElasticBand (`ENABLE_ELASTIC_BAND: True`, never released headless) or speed 0.5 below WALK's 0.8 minimum; SLOW_WALK was never tested. The runbook was deleted from `origin/dev` [inferred] | `unitree_sdk2py_bridge.py:366-395`; `git show f929f8b1^:docs/g1/groot_sonic/sonic_planner_topic_phase1.html` | S1 adds "release the band" and tests SLOW_WALK |
| 8 | `go2_leg_bridge` `BridgeCore` is **not** reusable by swapping the API: Start() is a Go2 stand-up, `OnCmdVel` calls Move per message, stale zeroes once, shutdown = StopMove+StandDown. Reusable as a pattern only (params, injected logger/sleeper, `enable_motion` gate, API+Fake, CMake targets, SIGINT handling) | `bridge_core.cpp:34-156`, `sport_api.hpp:97-118` | G1 gets its own core with a 10 Hz timer decoupled from callbacks |
| 9 | Level frame needs more than `pc_to_scan.target_frame`: set `sliding_map` `base_frame` (it publishes `/scan_360` in it, with full rotation) and NeuPAN `frame.lidar` (NeuPAN ignores the scan header frame) to the level frame; **re-parent `base_link` under the level frame via `geometry.sensor_mount.parent`** (profile-only) to remove lever-arm sway for NeuPAN, atomic_move, mission_manager and map_planner (which hardcodes `base_link`) | `sliding_map.cpp:412,436`, `neupan config.yaml:25`, `bringup.launch.py:154-163`, `map_planner.cpp:413,520` | D6 |
| 10 | No Humble nav image exists (driver Dockerfile builds from source; Humble images "To do"); needs apt deps, NeuPAN pip stack (torch CPU, cvxpy, cvxpylayers, ecos, gctl) on Python 3.10, scoped `colcon --packages-up-to`, `scripts/lib` and `robots/` mounts | `go2_agx/ros2/README.md:~483-491`, `ros2_ws/README.md:36-37` | WS1 grows to 2.5–4 wk |
| 11 | ROS domain IDs disagree: ONS2 scripts 98, driver start script 42, Pulse 42, Unitree DDS 0, demo media gateway 0 (CycloneDDS, `--privileged`) | `start_odin_ros2.sh:82`, `g1_supervisor.py:337-342` | Pick one ONS2 domain; keep it apart from domain 0 |
| 12 | `atomic_move.launch.py` loads only the package config (no per-robot override); alignment/follow are launch-hardcoded; kick speed = `angular_max_vel` | `atomic_move_node.cpp:351`; `mission_manager.launch.py:70-107` | 10–30 lines of launch change each |
| 13 | Safety gate (3 s silence → `/neupan/stop`, cancel, 20 Hz zero) is robot-agnostic; two copies exist (`go2_agx_ros2` needs that package; `node_health_monitor.py:107` embeds one). A `scan_few_points` trip (<5 ranges in 0.05–30 m) may fire in an open hall with a 5 m `range_max` | `logic/safety_gate.py:127-182` | Reuse `node_health_monitor`'s; tune the trip |
| 14 | Odin driver Docker: headless launch also starts `pcd2depth` unconditionally; start script mounts maps `:ro` and `docker rm -f` on start, so a saved `.bin` is lost without a rw mount; USB tuning scripts are AGX-topology-specific (only rule line 1 is generic); `ons2_prepare_odin_reloc_config` seds a source-tree config and does not fit a Docker driver | `odin1_headless.launch.py:58`, `start_odin_ros2.sh:94`, `99-odin-usb.rules` | Small driver wrapper changes |
| 15 | "ONS2 on the Go2's Orin NX" is no precedent for driver + ONS2 + SONIC on one Orin NX: on the Go2 the AGX runs driver and perception | `go2_agx/README.md:1-60` | S3 must run all of them together |
| 16 | Demo: dispatch guard ends the tool span for non-kimodo/bricks frameworks without returning (adding a switch case double-ends it); `capabilityReady` returns false for other frameworks; `capabilitiesP` is device-independent so kind gating must happen after the `Promise.all` (`route.ts:517`); more extension points (`lib/realsonic.ts`, `app/api/robot/supervisor/route.ts` closed `ACTIONS`, `robot-view.ts`, `robot-supervisor-panel.tsx`, `voice-robot-console.tsx`, `device-container.tsx`, G1 HTTP routes) | `dispatch/route.ts:103-111`, `agent/route.ts:441-456` | Section 8 |
| 17 | G1 shadow: `status_json` 1.7–2.4 KB, whole doc ≈ 5.0 KB vs 7.5 KB cap; over the cap the publish is rejected and the heartbeat goes stale after 35 s | `g1_supervisor.py:1396`, `robot-iot.ts:30` | Compact nav status + own trim step |
| 18 | `install_g1.sh` copies only `g1_supervisor.py`; the robot's `kimodo_zmq_player.py` and motion server are copied from `~/Joao-Sousa-Demo`, not in git; `deploy_onboard.sh` is on no disk I could reach (pinned tree has `deploy.sh`) | `install_g1.sh:45-56` | Materials: fetch the robot copies |

### 1c. Rev 3 → rev 4: survey of the real robot (read-only, 2026-12-07)

Robot `unitree-g1-nx` (ROBOT_ID `g1-02`), reached as `G1_gripper` over Wi-Fi. Only `/home/unitree/palermo_dev/` was written. Evidence: commands run on the robot (not model reads).

| # | Finding | Plan impact |
|---|---|---|
| 1 | **PC2 = Jetson Orin NX 16 GB, 8 cores, JetPack 6.2.1 (L4T 36.4.3), MAXN**, Ubuntu 22.04, aarch64. Idle baseline (SONIC *not* running): per-core load ~20–35 %, load avg 1.0–1.9, RAM 5.3/15.6 GB used, swap 2/7.8 GB, tj ≈ 57 °C. Consumers: `media_gateway` (~0.5 core), `k3s-server` (~0.25 core, a k3s cluster with 30+ dead `csv-motion` pods and a crash-looping traefik LB), foxglove-bridge, map-relay, dex1 gripper server, jtop, two supervisor python processes | S3 starts from this baseline, not an empty machine. Ask the robot owners whether k3s/Pulse container can be stopped during nav tests. SONIC under load was **not** measured (would move the robot) |
| 2 | **Host already has ROS 2 Humble** (`ros-humble-desktop`, `ros-base`, colcon, CycloneDDS + `rmw_cyclonedds_cpp`, `foxglove_bridge`; 293 humble packages). **Not installed:** `rosbridge_suite`, `pointcloud_to_laserscan`, nav2. Docker 28.5.1 with the `nvidia` runtime, user in `docker` group (no sudo needed), 1.4 TB free | D1 stays Docker (isolation on a shared robot, no apt changes, NeuPAN pip stack), but a native Humble build is a possible fallback for the C++ bridge/driver. No sudo-free way to install the missing apt packages on the host |
| 3 | **A Humble Odin driver image recipe already exists**: `go2_agx/ros2/driver/Dockerfile` (`ros:humble-ros-base-jammy`, `-j2` build, driver f51051f) plus `start_odin_ros2.sh` (`--network host --ipc host --privileged`, `-v /dev/bus/usb`, domain 42). `go2_agx/ros2/test/Dockerfile` has an `sdk` stage that builds against the real Unitree SDK2 on arm64. So only the *nav* image (ONS2 nodes + rosbridge + NeuPAN deps) is missing | WS1 shrinks to 2–3.5 eng-wk. Reuse the driver image and the SDK-in-Docker pattern |
| 4 | ROS 2 graph on **domain 0**: `media_gateway`, `foxglove_map_relay`, a `/map` topic; foxglove-bridge on :8765 (domain 0), CycloneDDS with a 10 MB receive buffer (`~/.ros/cyclonedds.xml`, no interface pinning). Unitree DDS (`rt/*`) is also domain 0 on `enP8p1s0` | ONS2 must use its own domain (≠0, and ≠42 unless chosen deliberately); Foxglove for ONS2 needs a second bridge on another port/domain; keep ONS2 traffic off the robot LAN (host-only) |
| 5 | **Network:** `enP8p1s0` 192.168.123.164/24 (robot LAN, DDS), a USB Wi-Fi dongle `wlx…` 192.168.10.33/24 (RTL8852BU on the USB 2 bus; this is our SSH path), Tailscale, k3s flannel/cni0 | DDS multicast over Wi-Fi is not an option; the ZMQ path is loopback only. R19 |
| 6 | **USB:** `tegra-xusb` with two root hubs: USB 2 (480 M: hub with head camera/audio, Wi-Fi/BT dongle, FTDI quad-UART) and USB 3 (10 G root → Realtek RTS5411 5 G hub → **RealSense D435i**). `usbfs_memory_mb` = **16** (Odin README recommends 128 on slow hosts; `echo 128 > …` needs sudo and persistence). The Odin driver defaults to a strict USB 3.0 link check (`strict_usb3.0_check`). Which physical G1 ports reach the USB 3 root is unknown | S5b: confirm a free physical USB 3 port and that the D435i + Odin share the 5 G budget; plan a sudo step for `usbfs_memory_mb` and the udev rule (host change on a shared robot: needs the owners' OK) |
| 7 | **Dex1-1 gripper service runs** (`dex1_1_gripper_server --network enP8p1s0`): the hands carry grippers | The neutral arm pose and the planner's arm swing must be checked against Odin FoV and the mount (S5); gripper DDS stays on the LAN |
| 8 | **Motion server PUB is bound on `127.0.0.1:5556`** (loopback only); HTTP on `0.0.0.0:8092/8093`; SONIC runs with `--zmq-host localhost`. Supervisor and motion server run as `g1-supervisor.service` (uv scripts in `/opt/datamentors/voice-robot-demo`, args from `supervisor.env`) | Confirms D3: nav publishes via motion-server HTTP (`POST /planner`) or a loopback proxy, never a second bind. A bridge in Docker `--network host` reaches 8093 fine |
| 9 | **SONIC deploy actually in use** is `/home/unitree/tonifernandes_ws/GR00T-WholeBodyControl/gear_sonic_deploy` (fork `datamentors/GR00T-WholeBodyControl`, HEAD a2d58a2 = upstream sync, contains 7af6da1; `src/` unmodified). Binary `target/release/g1_deploy_onnx_ref` built Nov 3 (onnxruntime 1.16.3, TensorRT 10, libzmq, in-tree Unitree DDS), launched with `just run` through the untracked `deploy_onboard.sh`. **Its real default is `INPUT_TYPE_DEFAULT="manager"`; only the help text says `zmq_manager`** (I previously misreported this). Policy `policy/low_latency/*` (encoder `.trt`, decoder `.onnx`), planner `planner/target_vel/V2/planner_sonic.onnx` (+ `.trt`). No SONIC process is running while the supervisor is idle | Our start sequence must pass `--input-type zmq_manager` explicitly. Copy of `deploy_onboard.sh` saved to `g1-dev/robot-snapshot/`. Open question 2 answered |
| 10 | **Deployed demo scripts have drifted from git:** robot supervisor is **v1.9.0**, repo `origin/dev` is v1.10.0 (79 diff lines); robot `sonic_motion_server.py` (507 lines, uv script, contains Kimodo 30→50 fps resampling) differs from the repo's (432 lines, Cloudflare `--tunnel-token`, no resampling); a third copy in `~/Joao-Sousa-Demo/` (432 lines) differs from the repo by 152 diff lines (not analysed). Robot `kimodo_zmq_player.py` is in no repo path (repo has `_real.py`) | R15 confirmed. **The robot's `kimodo_zmq_player.py` sends the pose field `frame_index`; SONIC's `StreamedMotionMerger` (fork a2d58a2) requires `frame_indices`, which the repo's `kimodo_zmq_player_real.py` sends** — so streamed poses from the robot's copy are probably rejected ("Missing required fields"); not tested (no motion). Before WS6: reconcile (merge robot-only resampling into the repo, or confirm it is dead code) and never deploy the repo copy over the live one unmerged. Snapshots saved in `g1-dev/robot-snapshot/` |
| 11 | ONS2 `origin/dev`: Jazzy hardcoded at `ons2_lib.sh:59,62`; `go2_leg_bridge`, `go2_agx_ros2`, `ons2_bringup`, `sliding_map`, `atomic_move`, `neupan_ros`, `mission_manager`, `map_planner` all present; `pointcloud_to_laserscan` and `rosbridge_server` are runtime deps outside the packages | Confirms rev 3 section 1b #10 |
| 13 | **Docker's default bridge network does not work on the robot** (kernel has no iptables `raw` table: `docker build`/`run` fail creating the endpoint; `docker0` is DOWN, which is why the media gateway uses host networking). `--network host` works for build and run | Every ONS2/driver/bridge container uses `--network host` (the repo's driver script already does); Docker builds need `--network host` |
| 14 | **First implementation verified on the robot (aarch64):** `g1_sonic_nav_bridge` builds in ~30 s (`-j2`, in a `ros:humble-ros-base` + libzmq image) and its 27 gtests and the node↔ZMQ end-to-end check pass; loopback only, no actuator access | Bridge core/wire/node done (commits on `feat/g1-odin-nav`); next: motion-server relay + heartbeat gating (WS6), nav image (WS1) |
| 15 | **ONS2 ROS 2 stack verified on the robot (Humble, aarch64, Orin NX), mock Odin, `robots/g1` profile:** image `docker/Dockerfile.ros2-nav` builds (arm64 needs `packaging>=23` + Eigen for `diffcp`; Humble needs `setuptools==59.6.0`), 9 packages build in 4.6 min (`-j2`, 4 cores), and `scripts/ons2_smoke_ros2.sh g1` passes (sliding_map, `/scan_360`, NeuPAN action server with analytic DUNE, bridge node). Same smoke test passes on x86. No motion, no Odin | WS1 stack part done except the real Odin driver and the Go2/SW01 regression check |
| 16 | **First S3 datapoint (idle stack, mock Odin, no mission):** the ONS2 container uses ~1.6 cores and ~0.5 GB; whole-board RAM stayed ~4.9 GB, per-core load 15–35 % (baseline was ~25 %). Excludes the real Odin driver, active NeuPAN solving and SONIC | S3 still needs the full set running; this is a floor, not the answer |
| 17 | **Level frame implemented and verified (mock Odin, x86 + robot aarch64):** `level_frame` node (`odom → odin1_level`, position of the odometry pose, heading only; 4 gtests), `frames.level` in the profile drives `pc_to_scan.target_frame`, `sliding_map.base_frame` and the `base_link` mount parent, bringup rejects a NeuPAN `frame.lidar` that differs; the smoke test sways the mock 5° and checks the level frame has zero roll/pitch and `/scan_360` is published in it. **Not validated:** a real walking bag (does the Odin odometry quaternion carry the sway? Is the cloud stamp aligned with the TF?), the height slice on real geometry, `odometry_highfreq` | D6 code done; validation needs the Odin on the robot (S4) |
| 18 | **New hazard found while reworking the Controller: under `zmq_manager` the existing motion-server heartbeat (`command start=1` every ~0.2 s) would start CONTROL by itself the moment SONIC finishes Init (feet on the floor, robot on the crane).** `gamepad_manager` ignores `command`, which is why it never mattered. Fixed in the dev motion server: `--manual-start` latches `start=1` only after `POST /control/start` (6 s), and the supervisor passes it only when the controller args name `zmq_manager`. **Never run the deployed (robot) motion server with `zmq_manager`.** Also: SONIC defaults to PLANNER mode at launch and gives the planner 5 s to initialise after `planner=1`, so the dev motion server holds IDLE planner frames (10 Hz) after arming until the bridge's first frame | Implemented + tested with fakes (87 tests). **Unverified against the real SONIC binary** (line formats, keepalive sufficiency, start latch length): gantry spike S2 |
| 19 | **Navigation module + stack launcher implemented and verified with the mock Odin (x86 and robot aarch64):** `scripts/ons2_g1.sh` starts the `ons2-g1` container (runs as the user, host network, domain 97 loopback-only, optional `ONS2_CPUSET`); inside, `ons2_g1_stack.sh` brings up bringup + mission_manager + atomic_move + `robot_pose_publisher` (`/robot_pose`, map→base_link) + safety monitor + rosbridge :9090, bridge DISARMED. `g1_nav.NavStack` (supervisor v1.12) reaches it through rosbridge: pose, mission, bridge status, goto (needs planner mode, fresh pose, armed bridge, plan check), cancel, landmarks, stack start/stop, `/nav/*` HTTP + `voice_demo.nav.*` IoT, **stops (`nav.stop`, `nav.cancel`, `controller.stop`) run on their own thread, not the FIFO queue (R7 mitigated)**. 135 tests pass; the same probe passes on the robot against the live mock stack. Whole stack on the robot, idle, mock Odin: container ~0.8–1.6 cores, ~0.8 GB; board RAM ~5.4 GB. **Not done:** the real Odin driver container, real maps/mapping workflow, multi-waypoint missions, the web app side, teleop for mapping, `cloud` status/pose for the web map | Remaining nav work needs the Odin hardware or the web app |
| 12 | A live demo is running on the robot (supervisor, motion server on 8092/8093, IoT client) | Our dev supervisor must not run alongside it (same IoT client/shadow); use a different `ROBOT_ID`/thing or stop the service for tests (needs the owners/user's OK) |

## 2. Target architecture

```
                AWS IoT (voice_demo.*)
 Web app ───────────────────────────────┐   (Go2 path unchanged: voice_demo.go2.* → go2_supervisor.py)
 g1.nav.* tools, map/goto UI            ▼
                               g1_supervisor.py  [G1 PC2, Docker host]
                               ├ Controller: SONIC process (zmq_manager), arbitration, urgent stop lane
                               ├ motion server :5556 PUB  ◀── single `command` sender; planner + pose + command frames
                               └ nav module ── rosbridge ──┐
 Odin1 ──USB3──▶ Odin driver (Humble, headless, nav-only)   │
   /odin1/odometry, /odin1/cloud_slam, TF                   ▼
   level_frame node (odom→odin1_level) → pc_to_scan → sliding_map → NeuPAN/map_planner/mission_manager/atomic_move
                                                            │ /cmd_vel
                                                            ▼
                                         g1_sonic_nav_bridge (arm gate, clamp, heading, IDLE-on-stale)
                                                            │ planner frames (10 Hz) via motion-server socket
                                                            ▼
                                                  SONIC deploy (zmq_manager) → Unitree LowCmd
```

## 3. Design decisions

**D1. Platform.** ROS 2 Humble in Docker on JetPack 6. Needs a new nav image (apt deps, NeuPAN pip stack on Python 3.10, scoped colcon build `--packages-up-to` with `-j1/-j2`, `PYTHONPATH=scripts/lib`, mount `robots/`, `--init`, `--stop-signal SIGINT`). Parameterise `/opt/ros/<distro>` in `ons2_lib.sh` and the scripts; keep Jazzy as the default so SW01 is unchanged. Odin driver: init the submodule (`manifoldsdk/odin_ros_driver`, f51051f = v0.14.4, firmware v0.14.0), headless launch with `pcd2depth` made optional, depth/RGB/intensity streams off for nav-only, rw mount for map saving. Jazzy/Thor later (+2–4 wk, unverified). This image is shared work with the Go2's ROS 2 migration (also "To do").

**D2. Where ONS2 runs.** On the G1 PC2 in demo mode, together with SONIC, the Odin driver and the bridge. There is no precedent for that combination (**S3** decides). Fallback: an external Jetson on the G1 switch (weight/power budget; ZMQ then crosses the network).

**D3. Velocity route and ZMQ ownership.** ZMQ `planner` messages into SONIC `zmq_manager` (confirmed continuous). Rules:
- The demo's `sonic_motion_server.py` keeps the single PUB on :5556 (SONIC connects). The supervisor/bridge cannot publish on that socket, so the motion server gains `POST /planner` and `POST /command` (or a local ZMQ proxy the bridge feeds).
- **Exactly one `command` sender.** While nav is armed it sends `planner=1`; its heartbeat is gated (no `planner=0`, no pose publishing). Clip/streamed-motion playback and nav are mutually exclusive.
- Small SNDHWM or conflation on the PUB so stale frames don't replay after SONIC's up-to-5 s blocking in start/mode switch.
- SONIC state is read from the `g1_debug` stream on :5557 (no ack channel): use it for CONTROL/readiness and heading feedback.
- Later, ardia mode (option c): `TwistInputCommand` handler in the adapter, after fixing its wire format.
Prior art: `scripts/eval/groot_16_sonic/run_groot_sonic_bridge.py` (branch `origin/codex/ardia-ops-compose-arm`, correct wire, 10 Hz, eval-only); legacy `services/navigation/g1_cmd_vel_bridge.py` targets the stock loco service and is not usable with SONIC.

**D4. Bridge spec.**
- *Wire (accepted by a ported header parser):* frame = `topic` + 1280-byte NUL-padded JSON header + packed fields. Header: `{"v":1,"endian":"le","count":1,"fields":[{"name":"mode","dtype":"i32","shape":[1]},{"name":"movement","dtype":"f32","shape":[3]},{"name":"facing","dtype":"f32","shape":[3]},{"name":"speed","dtype":"f32","shape":[1]},{"name":"height","dtype":"f32","shape":[1]}]}` (only `fields` is required; `planner` needs `mode/movement/facing`; `command` needs `start/stop/planner`, u8/bool/i32). Build with `zmq_planner_sender.py` as reference; keep a golden-bytes test.
- *Rate:* 10 Hz, one message per tick from a timer decoupled from the `/cmd_vel` callback (SONIC planner thread 10 Hz, rcv_hwm 3).
- *Modes/speeds:* IDLE (0) below the floor; **SLOW_WALK (1) only**, floor 0.2 m/s, cap ~0.4–0.5, lateral ≤ 0.4; `speed` set explicitly; negative mode values are not clamped by SONIC so never send them.
- *Heading:* ψ is an absolute yaw target in the planner frame; `facing = [cosψ, sinψ, 0]` (never zero); `movement = normalize(vx·f + vy·perp(f))` with `perp(f) = (−fy, fx)`; rotate `cmd_vel` by the **measured** heading (odom yaw − yaw at start) rather than the commanded target; integrate `wz` (~2 rad/s at full command) with odom-yaw correction; re-zero ψ at `start` **and on every planner re-initialisation** (STREAMED→PLANNER). Zero movement = turn in place toward `facing`.
- *Replan behaviour:* replans on any change of mode, facing, height, and (non-static modes) speed or direction, or every 1.0 s while walking: quantise/hysteresis outputs to avoid constant replans.
- *Stale:* explicit **IDLE** (mode 0, movement 0, speed −1, current facing) when `/cmd_vel` is older than ~0.25 s; SONIC's 1000 ms auto-IDLE is only a backstop (the last walk command persists until then).
- *Arm/disarm:* an explicit service/command. `start`/`stop` belong to the Controller (process lifecycle), not to nav. No `vr_*` fields. Limits (clamp, accel, NaN→0) live in the bridge parameters, since the profile does not forward them.
- *Testing:* API interface + `FakeSonicApi` (pattern from `go2_leg_bridge`), gtests, golden-bytes wire test, a Python SUB using SONIC's parser rules, MuJoCo sim (x86; **release the elastic band**), and the ONS2 mock-Odin harness.

**D5. Output shaping.** NeuPAN is `diff` kinematics; vy only in stuck-escape; reverse speeds in escape. `atomic_move` publishes `/cmd_vel` directly (0.08 s pulses, kick = `angular_max_vel` 1.0 rad/s, `linear_min_vel` 0.15, `angular_min_vel` 0.45): below SONIC's floor and too aggressive. Needs a per-robot `atomic_move` config hook (launch change), alignment/follow switches exposed, lower angular limits, `max_speed/max_acce` in `planner.yaml`; enable `output_gain`, `cmd_w_lpf_alpha`, `smith_predictor` after measuring step response (port `chassis_response_test.py` to ROS 2). Disable follow mode on first bring-up (ROS 2 mission launch hardcodes it off).

**D6. Perception under tilt (leveling).** `pc_to_scan` projects into `odin1_base_link` (cloud is in `odom`), so torso tilt tilts the height slice (3° ≈ 7 cm at 1.3 m, ≈ 26 cm at 5 m).
- New ~120-line node publishing a yaw-only TF `odom → odin1_level` at ≥ cloud rate (stamp from odometry; best-effort /tf matches); optionally from `/odin1/odometry_highfreq` [verify].
- Set `pc_to_scan.target_frame`, `sliding_map base_frame` and NeuPAN `frame.lidar` to `odin1_level`; set `geometry.sensor_mount.parent: odin1_level` so `base_link` hangs under the level frame (profile-only, removes lever-arm sway for NeuPAN/atomic_move/mission_manager/map_planner).
- Expose `range_max` and scan angles in `bringup.launch.py`/profile (≈25 lines in `robot_profile.py` + bringup; do not add string keys to `pc_to_scan_parameters`, ROS 1 forwards that dict as roslaunch args).
- Slice for the G1: `min_height` around −1.1 m to cover the body envelope (derive from the measured mount); validate on a walking bag. Note `sliding_map` memory is 8 s per occupied cell and `/scan` is 90°.
- Safety gate `scan_few_points` may trip in open halls; tune it.

**D7. Odometry quality under gait.** Gate before tuning (S4): drift over a fixed loop, relocalization stability. Mitigations: stiffer/damped mount, mode 0 for mapless, leg-odometry fusion (out of ONS2 scope, +3–6 wk).

**D8. Mapping.** Mode 1 SLAM; save via `/odin1/save_map` or `set_param.sh save_map 1` → `.bin` in `customer_file/<map>.bin` (needs an rw mount in Docker); `pcd_to_pgm.py` with the G1 lidar height and slice; relocalization start-pose tolerance differs between sources (1 m/10° vs a 4 m/180° search radius in the repo config) [verify]. **Because the remote is dead under `zmq_manager`, the operator walks the G1 for mapping through the same bridge** (web/Foxglove joystick or keyboard publishing `/cmd_vel` or a teleop topic, with the same arm/IDLE gating); mapless first bring-up uses the SW01 mapless pattern (SLAM mode, empty map, identity `map→odom`).

**D9. Demo-app integration:** `nav` module inside `g1_supervisor.py` (one process; two supervisors share client_id/shadow `voice_demo` and would evict each other); arbitration in `Controller`; urgent stop lane; compact nav status; see section 8.

**D10. Odin mount/power.** Rigid, damped mount with a clear forward view not blocked by head sensors/arms; arms fixed in a neutral pose. Power: G1 12 V rail (reported 12 V/5 A XT30 [verify]) vs Odin 12 V 2 A rated, 24 W peak [verify]; fuse/regulate; short USB3 cable with strain relief. Apply udev rule (2207:0019, generic) and `usbfs_memory_mb` 128 [verify]; the AGX-specific USB scripts do not transfer. Use `/dev/v4l/by-id` for camera nodes since the Odin may add V4L2 devices (the demo hardcodes `/dev/video5`).

**D11. E-stop and operator override without the remote (decision needed).** Under `zmq_manager` the only software override is the supervisor's `o`, which damps the robot and exits SONIC; whether the Unitree remote still damps at firmware level after `ReleaseMode` is unverified. Options:
1. *(Recommended)* Layered: harness/gantry for all early tests; software soft-stop (IDLE) on a dedicated, never-queued path; hardware kill/power cutoff within reach; **spike S6** to test whether the remote's damping combo still works with SONIC running; and ask the SONIC owners to add the remote + planner to one manager (option 2) as a follow-up.
2. SONIC fork change so one manager takes both the remote and the `planner` topic (restores Start/Select/sticks and remote mapping); needs the owners.
3. Keep `gamepad_manager` and add a planner subscriber to it (fork change; keeps the remote, no `zmq_manager` migration).

*Prepared, not adopted (2026-12-11):* a variant of option 2 that touches only `zmq_manager.hpp` and the remote feed in `g1_deploy_onnx_ref.cpp` (Select+A = emergency stop; sticks take over from the planner stream while armed, nav resumes after 1 s released and an idle planner frame). See `G1_SONIC_REMOTE_PROPOSAL.md`: parked on the local branch `feat/zmq-manager-remote` of GR00T-WholeBodyControl, because the demo avoids a patched SONIC for now.

## 4. Materials needed to start

**Hardware:** Odin1 (firmware v0.14.x), short USB3 cable with strain relief, 12 V feed (XT30→DC5521, fuse), damped bracket, G1 EDU on a gantry/harness, **hardware e-stop/kill within reach**, wired remote (for firmware-level damping tests), spotter; spare compute option (Orin NX/AGX module within the ~3 kg payload [verify]); x86 Ubuntu machine for the SONIC MuJoCo sim and bridge tests.

**Software/repos:** ONS2 `origin/dev` with the `odin_ros_driver` submodule initialised (the `ros2_ws/README.md` path is wrong); `ardia-robotics` `origin/dev` + SONIC pin 7af6da1; branch `origin/codex/ardia-ops-compose-arm` (prior art); `zmq_planner_sender.py`; `dm-voice_robot_demo`; the Humble Docker tooling in `go2_agx/ros2/`; **the robot's own copies of `deploy_onboard.sh`, `kimodo_zmq_player.py` and the motion server** (not in git, copied from `~/Joao-Sousa-Demo` by `install_g1.sh`).

**Access/data:** SSH to the G1 PC2 (192.168.123.164), IoT `voice_demo` credentials for the G1 thing, Supabase migration access, Cloudflare tunnel config; Odin1 datasheet; Unitree G1 manual (expansion ports, mounting points); how the robot's SONIC binary was built.

**People:** SONIC owner (Eliano Marques) for D11 options 2/3; ardia adapter/Nav2 owners (Miguel Ascensão, Evan Heetderks) for later ardia mode; demo owner for Pulse/SONIC conflict rules.

## 5. Spikes (weeks 0–2, go/no-go)

| ID | Question | Pass |
|---|---|---|
| S1 | Does SONIC's planner walk continuously on the real robot with SLOW_WALK (and in MuJoCo with the elastic band released)? | Translates at commanded speed ±20 %, stable; else escalate to SONIC owners |
| S2 | Can the demo's SONIC run under `zmq_manager` with clips/streamed motions still working, the heartbeat gated, and a clean planner↔STREAMED switch? | Start sequence documented; no flip-flop; Controller diff validated against a ZMQManager-output fake and then the real binary |
| S3 | PC2 (Orin NX 16 GB, idle baseline already ~25 % CPU / 5.3 GB RAM, section 1c) headroom with SONIC + Odin driver (nav-only streams) + ONS2 + bridge all running, with and without k3s/Pulse container stopped | Combined CPU < ~70 %, RAM < ~12 GB, no SONIC loop overruns; else external Jetson |
| S4 | Odin odometry/vibration under walking | Drift < ~5 % path over 10 m loops; leveled slice acceptable |
| S5 | Odin FoV, blind spots, self-occlusion (incl. arm/gripper swing in planner mode) | ≥ 90° clear forward view |
| S5b | USB: free physical USB 3 port reaching the 10 G root, `strict_usb3.0_check` passes with the D435i streaming, `usbfs_memory_mb` 128 applied | Odin streams nav-only topics without `LIBUSB_ERROR_NO_MEM` for 30 min |
| S6 | Does the Unitree remote's damping combo still work with SONIC running under `zmq_manager`? | Documented yes/no; drives D11 |

## 6. Work breakdown (revised)

| WS | Deliverable | Effort (eng-wk) |
|---|---|---|
| 0 | Procurement, mount mock-up, power/USB, spikes S1–S6 | 1.5–2 |
| 1 | Humble nav Docker image (driver image recipe exists); distro parameterisation; headless Odin driver wrapper (optional depth, rw map mount); `ons2_g1.sh` + mapless + stop; domain IDs; first ONS2 ROS 2 run on real hardware | 2–3.5 |
| 2 | `g1_sonic_nav_bridge`: new core (10 Hz timer, heading state, mode/speed), ZMQ wire, arm/stale/IDLE gating, fake API, gtests, golden-bytes and sim tests | 2.5–3.5 |
| 3 | Locomotion tracking and tuning (gantry→floor), step-response tool port, NeuPAN/`atomic_move` overrides (launch hooks), speed floors, accel limits | 2–3.5 |
| 4 | Level-frame node, profile/bringup parameters, bag validation (code 3–5 days; validation dominates) | 1–1.5 |
| 5 | `robots/g1` profile + NeuPAN files (analytic DUNE), G1 mapping workflow and heights, teleop-for-mapping path, docs | 1–1.5 |
| 6 | Demo app: Controller rework for `zmq_manager`, heartbeat gating, motion-server endpoints, nav module, urgent lane, compact status/trim, e-stop UX, dispatch-guard fix, capabilities/agent gating, G1 UI, storage prefix, migration, tests | 4–6 |
| 7 | Integration and field validation: venue map, relocalization, missions, obstacles, hardening, runbook | 1.5–2.5 |
| | **Total** | **≈ 16–24** |

Calendar with two engineers (robotics + web/supervisor): ≈ 10–15 weeks, assuming hardware in week 1. WS6 starts after S2. WS1 overlaps with the Go2's own ROS 2 migration and benefits it.

Risk adders (not in the total): SONIC cannot walk continuously +2–4 wk; PC2 cannot host ONS2 +1–2 wk and hardware; Odin odometry degraded by gait +3–6 wk; D11 option 2/3 SONIC fork change +1–3 wk (owner dependent); Thor/Jazzy port +2–4 wk; ardia-mode integration +2–3 wk.

## 7. Blockers and risks (ranked)

| # | Risk | Likelihood / impact | Mitigation |
|---|---|---|---|
| R1 | SONIC planner translation not reproducible on hardware | Medium / High | S1; SONIC owners; elastic-band check |
| R2 | Remote lost under `zmq_manager`; `o` = limp + process exit; no tilt/fall check in SONIC CheckSafety | High / High (safety) | D11, S6, harness, hardware kill |
| R3 | Odin odometry degraded by gait | Medium / High | S4, damped mount, mode 0 |
| R4 | PC2 headroom insufficient (no precedent) | Medium / Medium | S3; external Jetson |
| R5 | Heartbeat/`command` flip-flop between planner and STREAMED (up to 5 s wait then stop) | High / High | Single command sender, gated heartbeat, tests |
| R6 | Controller choreography breaks (`#`/`@`, `]`, Enter, stale `streaming`, Remote button) | High / Medium | Controller rework + ZMQManager-output fake |
| R7 | G1 IoT stop is FIFO (waits behind in-flight `motion.play` ≤20 s or `control` ≤11 s) | High / High | Urgent lane (Go2 `URGENT` pattern) before any nav test |
| R8 | Two :5556 owners; two supervisors evicting each other | High / Medium | One owner; nav module inside `g1_supervisor` |
| R9 | ONS2 ROS 2 unproven on a real robot; no Humble nav image | High / Medium | WS1; mock-Odin bench first |
| R10 | NeuPAN/`atomic_move` outputs unsuitable for a humanoid | High / Medium | D5 |
| R11 | Shadow size >7.5 KB → rejected, heartbeat stale after 35 s | Medium / Medium | Compact nav status, trim step |
| R12 | Safety gate false trips (`scan_few_points`) | Medium / Medium | Tune; test in open hall |
| R13 | DDS domain mismatches (98 / 42 / 0) and CycloneDDS cross-talk | Medium / Medium | One ONS2 domain apart from 0 |
| R14 | Saved Odin maps lost in Docker (`:ro` mount, `docker rm -f`) | Medium / Medium | rw mount in the wrapper |
| R15 | Robot copies of the motion server/player and `deploy_onboard.sh` not in git | Medium / Medium | Fetch and commit; version-pin |
| R16 | Hardware unknowns (Odin FoV/mass/power; G1 rails, mount points, payload) | Medium / Medium | Datasheets in week 0 |
| R17 | Python supervisor tests not in CI; no G1 nav sim | High / Low | Add pytest job (40 tests pass today); extend `go2_sim_stack` |
| R19 | Shared robot: other tenants' services (k3s, media gateway, live demo supervisor on the same IoT client), host changes (usbfs, udev, apt) need owners' OK; Wi-Fi is the only dev path (RTL8852BU dongle) | High / Medium | Work only in `palermo_dev`, Docker `--network host` with own domain, coordinate stop windows, never touch `tonifernandes_ws` |
| R20 | Odin on the same USB 3 budget as the D435i; `usbfs_memory_mb` 16; unknown free physical USB 3 port | Medium / High | S5b |
| R21 | Arm/gripper swing in planner mode occludes Odin or hits the mount (Dex1-1 grippers fitted) | Medium / Medium | S5; mount placement; test on gantry |
| R22 | Live robot scripts drifted from git (supervisor 1.9.0 vs 1.10.0; two motion-server variants) | High / Medium | Reconcile before WS6; snapshots in `g1-dev/robot-snapshot/` |
| R18 | Chat motions on the tunnel transport bypass `safety.enableRealRobot` (likely) | Medium / Medium | Fix before nav goes live |

## 8. Demo-app changes (files to touch)

Robot side (`g1-motion-scripts/`):
- `g1_supervisor.py` `Controller`: launch with `--controller-args "--input-type zmq_manager real"`; parse `[ZMQManager] Switched to: PLANNER mode / STREAMED MOTION mode` into a new `mode` field and set `streaming` from it; `control()` starts via `command start=1` through the motion server (not a blind `]`); `play_clip`, `prepare_stream`, `ensure_streaming`, `restore_input` refuse or switch mode when nav is armed (and nav arm refuses while a clip/stream runs); remove/disable `to_gamepad`, `switch_input("gamepad")`, `voice_demo.controller.gamepad`; add `mode` to `status()`.
- Nav module: `stack.start|stop|arm|disarm`, `goto`, `map.*`, `landmark.*`, status, mapping teleop; reuse `go2_stack.py` `RosBridge`/`StackClient(ros2=True)` (ship it in `install_g1.sh`, add `websocket-client`).
- Urgent lane: split `_run_one` out of `_worker`, add an `URGENT` branch before enqueue (Go2 `go2_supervisor.py` ~2454–2589 as model), `stop` → IDLE (not `o`), a separate hard-stop action for `o`.
- Status: compact nav fields (map names, rounded pose, mission state) plus a trim step before the 7.5 KB cap.
- `sonic_motion_server.py`: gate the heartbeat, `POST /planner`, `POST /command`, heading re-zero, SNDHWM/conflation; add G1 `Api.post`/`do_GET` routes for the tunnel transport.
- Pose source: port `cloud_status` pose (`odin.pose.v1`, 2 Hz) from the `dev` fork or add a small publisher. Perception optional (Go2 `stack.start` requires YOLO/Florence health).

Web side (`apps/web`):
- `lib/robot-iot.ts`, new `lib/g1-nav.ts` (zod payloads, gate, status normaliser), `lib/realsonic.ts` (G1 IoT/tunnel transport), `app/api/robot/supervisor/route.ts` (closed `ACTIONS`/`SAFE_ACTIONS`), `lib/robot-view.ts`, `robot-supervisor-panel.tsx` (remove the Remote button), `components/voice-robot-console.tsx`, `device-container.tsx`.
- `app/api/capabilities/dispatch/route.ts`: fix the guard that ends the span before the switch, then add the nav case (resolve via `resolveSessionDevice`, kind "robot"); `lib/capabilities.ts`, `lib/robots.ts`, `lib/capability-health.ts` (needs a shadow-based probe; today returns false for non-kimodo/bricks).
- `app/api/agent/route.ts`: gate `g1.nav.*` on `runOnDevice.kind === "g1"` after the `Promise.all` (~:517); hybrid G1 prompt/tool set; ids must not start with `go2.`.
- UI: map/goto panels modelled on `components/go2/go2-map.tsx`, in `components/console/robot-stage.tsx`; multi-waypoint missions are new (`StartMission.srv` takes `waypoints[]`, `loop`, `temporary`).
- Storage `g1/maps/<device>/…`; camera suffix for an Odin camera; migration for capability seeds (no change to `conversations.robot`).
- Docs: README/`G1_DEMOS.md` are remote-centric and need a rewrite for `zmq_manager`.
- Tests: vitest/Playwright with the mock backend; Python supervisor tests with fakes (`PressStartRobot/ModeRobot`, `MotionStub`, `go2_fake_stack.py`); add a ZMQManager-output fake and the golden-bytes test.

## 8b. Web: combined tabs or a separate demo? (analysis, 2026-12-07)

Facts from the code (`dm-voice_robot_demo` at origin/dev a10369f):
- The Go2 is a *device kind* inside the one console. Adding it meant ~45 branch points in `voice-robot-console.tsx` (3,037 lines), a second prompt in `api/agent/route.ts` (963 lines), `resolveSessionDevice(kind:"go2")`, its own `/api/go2/*` routes, `lib/go2*.ts` (~2,100 lines) and `components/go2/` (~3,500 lines). The console was edited five times in the three weeks around the Go2 work.
- The call loop (speech recognition, TTS, streamed agent turn, orb) lives inline in the console. Reusable as libraries: `lib/agent-stream.ts`, `components/console/shared.ts` (TTS url, voice picking), `lib/agent-providers.ts`.
- One lease per *device row*, keyed by a per-tab `sessionId` (`vrd_session_id` in sessionStorage). `lib/robot-iot.ts` (IoT publish + shadow) and `lib/kvs-viewer.ts` do not care which page calls them.
- G1 camera = `<thing>.front_camera` (head camera, media gateway, works today, any signed-in user may watch). Go2 camera = `<thing>.odin_camera`, stricter gate. Nothing publishes an Odin1 stream on the G1 yet.
- G1 stage = supervisor / controller / clips; Go2 stage = map / sees / mission / people. Different mental models.
- SONIC under `zmq_manager` is in planner mode (walk) or streamed-motion mode (clips), never both; the supervisor already refuses `play` while nav is armed.

Options:
- **A. Combined**: nav tabs inside the G1 stage, a hybrid G1 agent (poses + nav).
- **B. Separate page in the same app** (`/g1-nav`): own client, own `/api/g1-nav/*`, own agent route; reuses auth, the `g1` device row and its lease, AWS IoT, KVS, LLM/TTS settings.
- **C. Separate deployment**: own Next app/Vercel project; shares at most the AWS thing (and, to keep exclusivity, the Supabase project).
- (D. a second device row of a new kind for the *same* robot: rejected, two leases on one robot.)

| Criterion | A combined | B separate page, same app | C separate deployment |
|---|---|---|---|
| One voice session that mixes poses and walking | yes (the real strength) | no: switch page, mode switch on the robot | no |
| Mode exclusivity (planner vs streamed) | UI must model it as a mode switch | robot already refuses; page owns its mode | same as B |
| One robot, one driver at a time | automatic (same lease) | automatic (same `g1` device row/lease) | only if it shares Supabase; else needs a new interlock |
| Regression risk to Go2 and G1 demos | high: shared 3k-line console and agent route, both e2e suites must be re-run | low: additive lines only (IoT type union) | none |
| Merge conflicts with parallel Go2 work | likely (same files) | rare | none |
| Camera and stage differences | one stage hosts two cameras and two gates | free choice per page | free |
| Voice/chat reuse | free | needs a trimmed call hook (~300–400 lines) or a later extraction | same, plus duplicated auth/settings |
| Admin traces, settings, role checks | free | free | duplicated or re-wired |
| Release independence | none | none (one deploy, route-isolated) | full |
| New code (rough) | ~1.5k edited in shared files + ~2k new | ~3–4k new, ≤10 shared lines | ~4–5k new + duplicated infra |
| Later merge into tabs | n/a | cheap if components are prop-driven | expensive |

Recommendation: **B**, built as a self-contained module (`components/g1nav/`, `lib/g1-nav*.ts`, `app/g1-nav/`, `app/api/g1-nav/`) that depends only on stable shared primitives. It meets "independent" without a second set of auth, leases and IAM, avoids touching the Go2-owned monolith, and keeps option A open: if the demo later needs "walk there, then wave" in one voice session, the prop-driven components move into a tab. Choose C only if the demo must ship on its own cadence or domain.

Limits of this analysis: line counts are from file sizes and the Go2 precedent, not a build; the Go2 web e2e suites were not run.

**Built (2026-12-07, demo repo branch `feat/g1-odin-nav`, local only):** option B as a separate `/g1-nav` page. `G1NavStage` is prop-driven (device, session, lease flag, `layout="page"|"embedded"`, feature config) so it can become a console tab later; the route also accepts the Go2 contract's `stack.arm/disarm` and `goto {target}` (gated as the G1 command), `toGo2Status()` lets the Go2 map and mission helpers read a G1, and `g1.nav.*` agent tools exist but are not wired. Robot side: `nav.map.export` (PGM→PNG, cropped, uploaded to presigned links). Verified: 151 Python tests, 789 vitest (incl. 63 new), 51 new Playwright tests on phone/tablet/desktop (axe clean), full desktop e2e 174/175 (the one failure, `settings.spec` "failed settings load", also fails on the unmodified base commit). Not verified: any real robot, real routes with Supabase, real presigned uploads, the camera. Details and the console-folding steps: `dm-voice_robot_demo/docs/G1_NAV_WEB.md`.

## 9. Running G1 and Go2 together

No large workaround needed (code read, not run):
- `activeRobotId` only feeds the capability registry for non-Go2 tools; Go2 flows ignore it; `go2` is `enabled=false`, so the active robot stays `g1`. The agent route picks the Go2 prompt by device kind.
- Leases are per device and per session (one device per session). With **two browsers on one PC or two PCs** the shared `localStorage` keys `vrd.deviceId`/`vrd.motionTarget` do not collide (separate profiles); two tabs in the **same** browser profile do collide (second tab defaults to the first robot and gets a 409 until switched): scope the keys per tab if that matters.
- IoT: separate things, client IDs (`<thing>-voice-demo`), command topics, policies; shadow name `voice_demo` is per thing. Ports differ (G1 8092/8093, Go2 8094; `9090`, `8084` are Go2-only) and the supervisors run on different hosts. No container-name conflict (`voice-demo-media-gateway` vs `odin-nav`); the media gateway's `--privileged -v /dev:/dev` and domain-0 CycloneDDS mean ONS2 needs another domain.
- Stack parity: real Go2 = ROS 1 Noetic in Docker (ONS2 on the Go2 computer, Odin + perception on an AGX); Go2 ROS 2 port merged on `dev` (sim uses it; real: leg bridge + Odin driver only). G1 = ROS 2 Humble in Docker. They converge when the Go2 moves to ROS 2.
- Keep Go2 safe while touching shared files: additive-only changes with unchanged defaults; run the Go2 vitest/Playwright suites and `test_go2_supervisor.py` (add a Python CI job first); per-robot override files for `atomic_move`/NeuPAN rather than changed defaults.
- Shared code size: roughly 6,000–8,000 new lines, 500–800 lines edited in shared files (ONS2 `ons2_lib.sh`, `bringup.launch.py`, `robot_profile.py`, `atomic_move` launch; web `agent/route.ts`, dispatch, capabilities, registry).

## 10. Phasing and gates

1. **Phase 0 (wk 0–2):** spikes S1–S6; lock D2, D3, D11. Gate: S1 and S4 pass; e-stop approach agreed.
2. **Phase 1 (wk 2–6):** Humble image, bridge, profile; mock-Odin and MuJoCo tests; Controller rework against the fake; gantry control tests (arm, stale, clamp, stop, urgent lane).
3. **Phase 2 (wk 5–9):** floor tests with harness; response data; tuning; mapless goto; leveled frame validated; demo nav module end to end on the gantry.
4. **Phase 3 (wk 8–13):** mapping/relocalization on the venue; waypoint missions; obstacles; web UI; safety review.
5. **Phase 4 (wk 12–15):** demo hardening, runbook, docs.
Gates: no floor test without harness + hardware kill + spotter until Phase 3; every new motion capability first on the gantry; no nav test before the urgent stop lane exists.

## 11. Open questions

1. D11: which e-stop approach (and S6 result)? Can the SONIC owners add remote + planner to one manager?
2. ~~What does the robot's `deploy_onboard.sh` accept?~~ Answered (section 1c #9): default input `manager`, `--zmq-host localhost`, `just run`. Still open: how the binary was built (Nov 3) and whether we build our own copy in `palermo_dev`.
3. Combined PC2 headroom (S3); can an extra Jetson/Thor ride on the robot?
4. Odin1 datasheet: FoV (90° vs 120°), mass, power; G1 expansion-port ratings and mounting points.
5. Relocalization tolerance (1 m/10° vs repo search radius 4 m/180°) and Odin `usbfs_memory_mb` guidance.
6. Thor software baseline (JP7/Ubuntu 24.04/Jazzy) and when the Go2 moves to ROS 2.
7. Odin yaw during a walk (section 12.6): is the sensor's heading stable relative to the torso, and is the sign/axis convention right? Until answered, only short straight goals are trustworthy.

## 12. Bring-up log: newer G1 (unitree@192.168.10.220), 2026-12-09

Status: the stack runs on the real Odin (mapless, bridge DISARMED, no SONIC, nothing moved the robot). Next: web page against the live stack, SONIC/joint comparison with the first robot, then arming (needs explicit discussion).

**Odin firmware.** The unit shipped with soc 0.11.1 (slam 0.11.3, MCU 1.6.2); driver 0.14.4 refuses anything below 0.13.0 (README asks for 0.14.0). Flashed with the vendor pack ([Firmware Upgrade page](https://manifoldtechltd.github.io/wiki/en/odin_series/odin1/9.%20Firmware%20Upgrade.html), pack `odin1_firmware_update_0.14.7`, tool 0.7.0 aarch64) from the robot itself: soc **0.14.7**, daemon 0.6.1, install 0.15.1, MCU **1.8.2**, kernel 5.10.209. `sudo ./update.sh` (the USB node is root-only); about 3 min of transfer, then the Odin reboots and reconnects in ~140 s (this release also upgrades the MCU). Failed transfers change nothing on the device; never cut power during the flash. Afterwards: power-cycle the Odin. The wiki gives no way to read the version back; the driver prints `soc_version` at start.

**USB.** The Odin only reached 5000M after the adapter was reseated (it first came up at 480M through the adapter's USB 2.0 half). The link is marginal: the kernel logged "cannot reset (err -71), maybe the USB cable is bad" at 22:51 and again in bursts at 23:09, 23:14 and 23:26–27, likely from handling the cable while moving the Odin. After any drop the driver container stays on "waiting for reconnection" and needs a restart (`scripts/ons2_g1_odin.sh start`). Give the cable strain relief at the neck. Follow-up: restart the driver automatically when the device is lost.

**Three bring-up bugs (fixed, branch `feat/g1-odin-nav`).**
1. The `ons2-nav` image defaults to `ROS_LOCALHOST_ONLY=0`; the loopback-only driver was then only half discovered (`/odin1/*` invisible, `/scan_360` never appeared). `ons2_g1_stack.sh` forces 1.
2. `--device /dev/bus/usb` only copies the nodes that exist at start, so a re-enumerated Odin was never seen again. `ons2_g1_odin.sh` bind-mounts the directory (cgroup rule `c 189:* rmw`).
3. The G1 driver config copied `use_host_ros_time: 0`: stamps on the Odin's own clock (~2000 s) made every wall-clock check (node_health_monitor TF freshness, safety gate) report stale. The Go2 uses `1`; the G1 config now does too.

**Measured with the real Odin (robot idle, stack up).** `/odin1/odometry` 10.3 Hz, `/odin1/cloud_slam` 10.3 Hz, `/scan_raw` and `/scan_360` ~10 Hz, `/odin1/odometry_highfreq` ~400 Hz, `/odin1/imu` ~325 Hz; health monitor all OK; bridge `armed:false, enable_output:false, sink:none`.

**Mount (estimates, to be refined).** The Odin sits on the neck facing forward, upright. Values used in `robots/g1/robot.yaml` (accepted for now, not measured with a tape):

| Quantity | Value | Where |
|---|---|---|
| Pelvis origin height above the floor | 0.78 m | derives `z` |
| Odin centre height above the floor | 1.38 m | derives `z` and the height slice |
| Odin forward of the pelvis | +0.10 m | `sensor_mount.x = -0.10` (base_link behind the sensor) |
| Odin left of the pelvis | 0 m | `sensor_mount.y = 0` |
| Pelvis below the Odin | 0.60 m | `sensor_mount.z = -0.60` |
| Odin front direction vs robot front | straight ahead (yaw 0) | `sensor_mount.yaw = 0`, **not yet verified** |
| Obstacle band (relative to the sensor, level frame) | `min_height -0.90`, `max_height 0.15` since 2026-12-10 (was -0.85 / 0.10); a vertical band collapsed to 2-D, not a thin plane | `navigation:` |
| Footprint (arms and grippers included) | 0.30 m front-back, 0.55 m left-right, 0.10 m margin | `geometry.footprint` |

Tilt from the Odin IMU at rest: pitch about -1.6°, roll 0.8°, so the sensor is effectively level (the odometry heading at start is arbitrary and irrelevant to the level frame). To do: (a) verify yaw with a passive check, a person standing 1.5 m in front of the chest and the bearing read from `/scan_360`; (b) tape-measure the heights and offsets; (c) check which body parts (arms, head, camera mount) fall inside the scan and mask them if needed.

**Measured from the live cloud (2026-12-10, robot on the crane, stationary).** The floor sits at about -1.04 m (1 m range) to -1.16 m (5 m) relative to the sensor, so the Odin is about **1.1 m above the floor** as the robot hangs (not the 1.38 m estimated above; re-measure standing on the floor). The floor falls away by about 10 cm over 4 m, a residual of roughly 1.4° in the gravity alignment, in the safe direction for the band's lower edge. The nearest floor return is 0.94 m from the sensor: the floor around the feet is not seen (the SLAM cloud spans about ±58° forward). With the floor at about -1.1 m, the old `min_height -0.85` started 20-25 cm above the floor; the band is now -0.90 / +0.15 (14-26 cm above the floor at the lower edge; checked on the live scan, no floor ring). Obstacles lower than the band (curbs, thresholds, cables, low boxes) are not in the map; points above `+0.15` (head height, overhangs) are not either; the ceiling is at about +1.7 m. `pc_to_scan` only uses ±45° of the forward view and the sliding map forgets blind-spot cells after 8 s.

**Run it** (on the robot, in `~/palermo_dev/Odin-Nav-Stack2`; nothing arms or moves):

    scripts/ons2_g1_odin.sh start      # Odin driver container, ROS domain 97, loopback only
    ONS2_CPUSET=0-3 scripts/ons2_g1.sh start   # stack, waits for READY (bridge DISARMED)
    scripts/ons2_g1.sh logs            # status; stop with ons2_g1.sh stop, then ons2_g1_odin.sh stop

### 12.1 Later findings (2026-12-09/10)

- **NeuPAN ROS wrapper:** rclpy asserts `float` at attribute assignment, so numpy scalars and int yaw values crashed the first mission (`The 'x' field must be of type 'float'`). Casts live in `NeuPAN/neupan/ros/neupan_ros.py` (path, cmd_vel, markers); config-sourced marker sizes are not cast yet.
- **Camera:** the driver only starts the RGB stream when `sendrgb: 1`; `sendrgbcompressed: 1` alone does nothing. Both are on in `robots/g1/odin/control_command_odom.yaml`.
- **DDS scope:** `ONS2_ROS_LOCALHOST_ONLY` (default 1) is the single knob for the driver container (`ons2_g1_odin.sh`) and the nav container (`ons2_g1.sh` passes it as an env var, so `docker exec` sees it too).
- **Foxglove:** `foxglove_bridge` on 127.0.0.1:8765 inside the nav container, viewed through an SSH tunnel; not yet part of the launcher.
- **Planning-only mission test:** goal accepted, NAVIGATING, `/cmd_vel` produced, bridge disarmed, cancel works.
- **Known gaps (not fixed):** `/robot_pose` keeps republishing the last TF after the driver stops (the stamp is old but the supervisor stamps receipt time), and nothing restarts the Odin driver after a USB drop.

### 12.2 Safety hardening and /g1-nav test (2026-12-10)

- **Stop path (supervisor):** `nav_stop` runs cancel, bridge disarm and the motion-server relay disarm at once (3 s timeout on the relay, one shared 4 s join); `/controller/stop` (Stop WBC) no longer waits for navigation bookkeeping; a STOP that lands while `nav_arm` is in flight wins (stop counter), and `nav_arm` is refused without a fresh pose. The relay (`sonic_motion_server.NavRelay`) now drops planner frames that are not IDLE/SLOW_WALK, not finite, not unit-length, faster than 0.5 m/s or with a height override.
- **Pose freshness:** `robot_pose_publisher` publishes nothing when `map -> base_link` is older than `max_age_s` (3 s). Checked live by pausing the Odin driver: `/robot_pose` went silent and the health monitor engaged the zero-velocity brake. A paused driver then loses the device ("Waiting for device reconnection"): restart it with `scripts/ons2_g1_odin.sh start`.
- **Supervisor adoption:** `/status` and the shadow adopt a nav stack that is already running (rate limited to once per 5 s), so a stack started by hand shows as connected.
- **Test setup on the robot** (nothing under /opt touched): `~/palermo_dev/tmp/g1nav_test/start.sh` runs the new supervisor on :8192 with a stub motion server (no SONIC), auth on, no IoT, no tunnel, no auto-control, `--deploy-dir /nonexistent`. Result: pose, mission and bridge state are real; arm refused (controller not in zmq_manager control), goto refused (not armed), cancel/stop answer, landmark save/delete use the live pose. The page (`/g1-nav`) renders that real status (replayed through the e2e harness; not a live Next + Supabase run). Not tested: a live Next server against the robot, the IoT link, camera.
- **Production supervisor** on the robot is the system service `g1-supervisor.service` (v1.8.1 from 2026-11-05, no nav module, in /opt/datamentors/voice-robot-demo). Putting the new one live means `scripts/g1/deploy.sh` (sudo, service restart); not done.
- **Maps:** none exist for this G1 (only the blank `empty` grid). The G1 launcher runs the Odin in odometry mode (`custom_map_mode: 0`) with an identity `map -> odom`; `--map=NAME` only loads a grid yaml, with no relocalization. To localize against a map it needs the Odin `.bin` relocalization map plus the grid (`.pgm/.yaml`), `custom_map_mode: 2` with `relocalization_map_abs_path`, and no static identity TF.

### 12.3 Relocalization on the restaurant map (2026-12-10)

- **Files:** `restaurant_walls.pgm/.yaml` (581x1053 cells at 0.05 m, origin -10.92/-19.92, built from the Go2's Odin on 2 Dec) in `ros2_ws/src/map_planner/maps/` (kept in the local worktree too: `sync_to_g1.sh` uses `rsync --delete`); the 1.3 GB `restaurant_walls.bin` in `~/palermo_dev/odin_maps/` on the robot.
- **Run:** `ODIN_MAPS=$HOME/palermo_dev/odin_maps scripts/ons2_g1_odin.sh start --map=restaurant_walls`, then `ONS2_CPUSET=0-3 scripts/ons2_g1.sh start --map=restaurant_walls`. The launcher writes a copy of the profile config with `custom_map_mode: 2`, the in-container `.bin` path, search radius 10 m and rotation 180 deg (`ODIN_INIT_POS`, `ODIN_SEARCH_RADIUS`, `ODIN_MAX_ROT_DEG` tune it); the driver publishes TF map->odom after "relocalization success", and the stack waits for it.
- **Result (robot hanging in the SE corner of the hall):** relocalized about 5 s after the driver was ready, with no initial pose given. Sensor at (6.18, -3.47) in the map, heading 113 deg, height -0.32 in the map's z. Check: 81% of about 14,000 cloud points within 0.2 m of a wall cell, falling to 0.38 at -10 deg and 0.58 at +5 deg, and to 0.34-0.70 for 0.5 m shifts, so heading is good to about 2 deg and position to about 0.3 m. `/robot_pose` 5 Hz in frame `map`; health all OK. `shadow_only` plans: two reachable goals OK, occupied and out-of-map goals refused.
- **Known gaps:** the supervisor's `stack.start {map}` starts only the nav stack, not the driver in relocalization mode, so the driver must be restarted by hand for a map; the map's z origin is about 1 m off the G1's sensor height (the map came from the Go2), which does not matter for the 2D planner but was not studied further; no motion was commanded.

### 12.4 Object detection, tracks and semantic map (2026-12-10, no motion)

- **Pieces:** the Go2's perception nodes (`go2_agx_ros2`: `yolo_detector`, `florence_relay`, frame server) are reused as they are; the models run ROS-free in their own container `odin-gpu-g1` (image `odin-gpu:go2`, nvidia runtime) with YOLOv5l on `127.0.0.1:8750` and Florence-2 on `127.0.0.1:8740`. New: `object_tracker` (below), the options `--perception [--no-florence]` and `--foxglove` of `scripts/ons2_g1.sh`, and `scripts/ons2_g1_perception.sh setup|start|stop|status|logs` for the model container.
- **Frames:** the Odin driver publishes no `camera_link`. Detections are in `camera_0` (driver TF `odom -> camera_0`, optical: z forward, x right); the tracker moves them into `map` with the TF of the photo's time. The nodes are started WITHOUT `yolo_cmd_bridge` (its go/follow commands start missions) and without `cloud_status`.
- **Driver streams and depth:** `control_command_odom.yaml` has `sendrgbundistort: 1` (`/odin1/image/undistorted`, 1600x1296) and `senddtof: 1` (`/odin1/cloud_raw`, 49152 points/frame at ~11 Hz); the driver has to be restarted for them. The vendor depth completion (`senddepth: 1`, node `pcd2depth`) was tried first: on this robot it burned ~1.4 cores, published nothing, and at driver start it can lose a race with the driver writing `calib.yaml` (`Error preparing parameters ... cam_0.image_width`, node dies). So `senddepth: 0` and the new node `lidar_depth` (`logic/lidar_depth.py`) projects the raw cloud through the calibrated `Tcl_0` and the pinhole intrinsics into the same topic `/odin1/depth_img_competetion` (32FC1 m, 5 Hz, nearest point per pixel, each point splatted over 5x5 px); the detectors need no change. Cause of the vendor node's silence not found (stamps of cloud and image agree within 40 ms).
- **Tracks:** `/tracks` (`vision_msgs/Detection3DArray`, map frame, `id` = track id, `class_id` = class name), `/semantic_map/markers` (`MarkerArray`: a box and a label per confirmed track, faded when out of view), `/semantic_map/objects` (JSON, latched). A detection joins the nearest track of the same class inside 0.8 m (people 1.5 m); a track is confirmed after 3 hits; confirmed static objects stay in the map for 15 min after they leave the view, people/animals for 8 s; both YOLO and Florence-2 (`/florence/objects_3d`) feed it. Rules and tests: `logic/tracks.py`, `test/test_tracks.py`. Verified on the robot with synthetic detections through the real TF (they land in `map`).
- **Foxglove:** `--foxglove` starts `foxglove_bridge` on `127.0.0.1:8765` inside the nav container; open it through `ssh -L 8765:127.0.0.1:8765 unitree@192.168.10.220`. Useful topics: `/yolo_debug_image/compressed`, `/yolo_detections_3d`, `/tracks`, `/semantic_map/markers`, `/odin1/cloud_slam`, the map, `/florence/command` + `/florence/result`.
- **Network on this robot:** DNS/GitHub/HuggingFace fail intermittently ("No route to host", name resolution): the GPU image build needs retries (`~/palermo_dev/tmp/pull_gpu.sh`), the YOLO weights were downloaded on the workstation and copied.
- **Load:** with the driver, the nav stack, the media gateway and the image build the 8 cores sit at load ~10 and SSH drops for a few seconds (it is not a reboot: uptime was unbroken). The perception stack adds the GPU services on top: watch `uptime`.

### 12.5 Reuse of the Go2 perception code and naming (decision, 2026-12-10)

- **Decision:** the G1 reuses the Go2's perception code and container image; it does not fork them. Both robots then run the same model code, and a fix on one reaches the other. New code and new names for shared things are robot-neutral; the existing Go2 names stay until a dedicated rename.
- **What is robot-specific and what is not:**
  - *Neutral:* the model services (YOLOv5l, Florence-2, camera frame server: ROS-free HTTP services in a JetPack r36.4 container, built for an Orin, same image on the G1's Orin NX), and the nodes `yolo_detector`, `florence_relay`, `cloud_status` and `object_tracker`. Only launch arguments differ per robot (`camera_frame` = `camera_0` on the G1, the `calib.yaml` path, topic names).
  - *Go2 only:* `yolo_cmd_bridge` (go/follow/mission commands), `safety_gate`, `launch_gate`. They are not started on the G1 (`cmd_bridge:=false`).
  - The `go2` and `agx` in `go2_agx_ros2`, `go2_agx/agx/`, `odin-gpu:go2` and `go2_agx_perception.launch.py` are historical (the Go2 plus an AGX Orin), not a technical dependency.
- **Why no rename now:** the Go2 work lives on other branches and its launch scripts and the robot sync point at these names; renaming mid bring-up would conflict with them and add no function.
- **Now (cheap, new things only):** use a neutral image tag (for example `odin-perception-gpu:latest`, with `odin-gpu:go2` kept as an alias; `scripts/ons2_g1_perception.sh` already reads `ODIN_GPU_IMAGE`); keep the neutral topic names (`/tracks`, `/semantic_map/*`).
- **Later, as its own change once the G1 works end to end, with the owners of the Go2 branches:** split a neutral `ons2_perception` package (detector, Florence relay, tracker, cloud status) out of `go2_agx_ros2`; leave `yolo_cmd_bridge`, `safety_gate`, `launch_gate` in a thin Go2 package; move `go2_agx/agx/` tooling and the Dockerfile to a neutral `perception/` folder; update the launch files and scripts; check that both robots still start.
- **Status:** the image tag and package split above are not done yet; the tracker (`object_tracker`) was added inside `go2_agx_ros2` for now.
- **Result (robot in the crane, no motion):** YOLOv5l PyTorch FP16 ~155 ms/image, `/yolo_detections(_3d)` 5-6 Hz; Florence-2 loads in 10 s and a `chair` query answers in ~2 s with lidar distances; `/tracks` and `/semantic_map/*` at 2 Hz held 9 confirmed objects (chairs, people, laptop, TVs) in the map frame, Florence and YOLO merged into one track. Foxglove advertises all of these topics. The TensorRT engine (`yolo_trt`, ~50 ms) is not built yet.
- **Start order:** `scripts/ons2_g1_odin.sh start --map=restaurant_walls` (driver, relocalizes), `scripts/ons2_g1_perception.sh start` (model services), `ONS2_PERCEPTION_DIR=... ONS2_CPUSET=0-3 scripts/ons2_g1.sh start --map=restaurant_walls --perception --foxglove`. Stop: `ons2_g1.sh stop`, `ons2_g1_perception.sh stop`, `ons2_g1_odin.sh stop`. On the robot `ONS2_PERCEPTION_DIR=$HOME/palermo_dev/perception` (weights, yolo code, calib.yaml, odin-perception code, model logs).
- **Not done / open:** tracks and objects are on the web page `/g1-nav` (done, 2026-12-10); no persistence of the semantic map across restarts; the YOLO class list is COCO (80); the Florence label is only used when the user sends a query (no automatic periodic search); `yolo_cmd_bridge` is deliberately not started.
- **TensorRT YOLO (built; running since 2026-12-11, ~22 ms/image against 155 ms with PyTorch):** `scripts/ons2_g1_perception.sh build-engine` builds the YOLOv5l FP16 engine once in a docker run of `odin-gpu:go2` into `$ONS2_PERCEPTION_DIR/trt` (a host folder, so it survives stack and container restarts); `start` uses it when `engine.meta` matches the container's TensorRT version, else PyTorch. First try failed (`insufficient memory`: the Orin's GPU shares the 16 GB RAM, ~2.3 GB were free) with a 2 GB workspace; with 1 GB (`ONS2_TRT_WORKSPACE_MB`) the build finished on the robot (92 MB, TensorRT 10.3.0). 
- **Web (/g1-nav):** `g1_nav.py` relays `/semantic_map/objects` as `status.nav.objects` / `status.nav.florence` and has the commands `look` and `find` (see dm-voice_robot_demo `docs/G1_NAV_WEB.md`). Tested against fakes and the Playwright simulator only, not yet against the live stack (the robot did not accept SSH at the end of this session).

### 12.6 First SONIC motion from the navigation stack (2026-12-11, robot on the crane)

The robot (now `unitree@192.168.10.222` after a reboot with a new battery) hung on the crane with the operator next to it and `~/palermo_dev/EMERGENCY_STOP.sh` ready. The nav-capable supervisor ran from `~/palermo_dev/tmp/g1nav_test/start_real.sh` (real SONIC, real motion server, auth on, `--controller-log`), with the production `g1-supervisor.service` stopped by the operator beforehand (it would hold :8092/:8093).

- **Sequence that worked:** Odin driver relocalized on `restaurant_walls`; perception up; nav stack up with `ONS2_G1_ENABLE_OUTPUT=1` but disarmed; `/controller/start` (SONIC to `wait_for_control`, `zmq_manager`); `/controller/control` (joints ramp to the default pose, state `control`, stable, no errors); `/nav/arm` (SONIC `planner_motion` in under a second, relay forwarding IDLE at 10 Hz, 0 dropped, bridge `heading_ok`); `/nav/goto` 1.5 m ahead in the map frame: NAVIGATING, SLOW_WALK frames forwarded, then ALIGNING and COMPLETED with the Odin pose 0.06 m from the goal after about 28 s; `/nav/disarm` returned SONIC to the streamed stand with the controller still in `control`.
- **What had to be fixed to get there** (all in dm-voice_robot_demo, `g1-motion-scripts`):
  1. `kimodo_zmq_player_real.py` named the pose frame field `frame_indices`; SONIC requires `frame_index`, so every pose frame was rejected and control never started.
  2. `sonic_motion_server.py` had no dependency header (numpy, pyzmq) and reads the robot's stand pose from `ROBOT_STAND_DIR` (default `./stand` next to it: in production `/opt/datamentors/voice-robot-demo/stand`). That pose is this robot's own measured data, not in git, so a synced checkout never has it and `sync_to_g1.sh` (`rsync --delete`) removes any copy put there. `scripts/g1/run_nav_dev.sh` points the variable at the service's copy.
  3. `zmq_manager` has two start paths: `command start=1` counts only in PLANNER mode, but the motion server's heartbeat (`planner=0`) puts SONIC in STREAMED mode at once, where start is the pose interface's `]` key. `Controller._start_via_motion_server` now sends both.
  4. The supervisor status exposes 8 controller lines while SONIC prints ~150/s: `--controller-log FILE` writes the output (minus the per-frame ZMQ noise) to a file, reset at each start.
- **Observed, not understood:** the first ~10 s of the mission the planner asked for a turn in place, which the relay drops by design (141 frames dropped over the run); while walking the Odin yaw swung between about 0.6 and 2.2 rad, so the path was curved. Either the Odin axis/sign convention is off or the sensor moves with the torso; the operator said afterwards that it "seems to have worked".
- **Semantic map (G1 stack):** `ons2_g1_stack.sh` starts the tracker with `track_min_hits:=8` (an object counts as tracked after 8 detections, Go2 default 3) and `track_ttl_s:=60` (forgotten 60 s after it was last seen, Go2 default 900 s); the tracker lives in the `ons2-g1` container, so stopping the stack also empties the map.
- **Still unverified on the real robot:** backward and sideways walking; turn-in-place; the 1 s planner timeout when the bridge stops sending; behaviour of the remote e-stop under `zmq_manager` (it does not work; only the software `o` key and `EMERGENCY_STOP.sh`); walking on the ground instead of the crane; a mission longer than ~2 m.
- **State left behind:** disarmed, SONIC, nav stack and the test supervisor stopped; the production service running again (v1.8.1, no nav module). Deploying the new supervisor to production (`scripts/g1/deploy.sh`) is still not done and needs the operator.

### 12.7 Third run, driven like the page (2026-12-11, crane)

- Started with `scripts/g1/run_nav_dev.sh` (new launcher) and the supervisor API: stack up in about 40 s, SONIC control and arming as before. Semantic map now needs 8 detections per object and forgets after 60 s (`ons2_g1_stack.sh`; Go2 defaults unchanged).
- Goals: 1 m forward failed twice (relay dropped 151 turn-in-place frames, NeuPAN "feedback frozen" after 15 s; once `START_OCCUPIED` from the planner at that spot); 2 m forward walked about 2.2 m and stopped 0.3 m short in ALIGNING; `find` of "humanoid robot with arms raised" (Florence, 3.1 m ahead) then a goto 1 m short of it walked about 2 m and stopped 0.5 m short in ALIGNING. Dropped frames over the run: 350, always "SLOW_WALK needs a unit movement vector".
- Open, same cause: turn-in-place (start or final heading alignment) is dropped by the relay. Next: verify SONIC's in-place turn on the gantry with the user's approval, or set the goal yaw to the arrival heading so ALIGNING has nothing to turn.
- The Unitree remote (Select+A e-stop, stick takeover) was prototyped on a SONIC branch and parked; see `G1_SONIC_REMOTE_PROPOSAL.md`.

### 12.8 Fixes after the fourth run (walking, no crane); run on the robot in 12.10

The fourth run walked stably without the crane. Report: goals worked only in clear space, turning in place failed, the heading weaved, follow was missing. Changes (Odin-Nav-Stack2 unless noted):

| Finding | Change |
|---|---|
| `START_OCCUPIED` near furniture | `robots/g1/robot.yaml navigation.path_min_clear_m: 0.05` (default 0.10), carried through `robot_profile.py` into the planner's parameters |
| Turn in place dropped by the relay | SONIC turns in place when the movement is ~0 and the **facing** moves (`planner_onnx.md`; keyboard Q/E and the gamepad do this with mode IDLE). The bridge now sends IDLE + a moving facing target; the `turn_in_place` switch and SLOW_WALK-with-zero-vector are gone; the relay still refuses a SLOW_WALK without a direction (message updated) |
| Yaw weave (limit cycle between NeuPAN's wz 0.8 and SONIC's slow turn) | `bridge.common.max_angular_vel` and `yaw_rate_cap` 0.35 rad/s, `neupan/planner.yaml max_speed [0.40, 0.35]`, `turn_deadband` 0.08, `yaw_lead_max` 0.25 rad: the robot keeps facing the objects in front of it |
| Latency | bridge `rate_hz` 20 (SONIC applies the newest of 10 Hz planner frames); tracker `rate_hz` 5; `dynamic_replan_cooldown_sec` 0.25 |
| Follow | `ons2_g1_stack.sh` starts mission_manager with `enable_dynamic_mode:=true`; dm-voice_robot_demo `g1_follow.py` drives `/waypoint_manager/set_dynamic_mode` and `/waypoint_manager/dynamic_goal` from a track id (see `G1_NAV_WEB.md`) |
| Deploy | `install_g1.sh --voice`, `scripts/g1/deploy_voice.sh`, `deploy.sh` ships `g1_follow.py` and `g1_cues.py` (dm-voice_robot_demo) |

Bridge unit tests (docker `g1-bridge-dev:humble`): 22 NavCore + 5 bridge tests pass, including the IDLE turn and the yaw-cap rate limit. First thing to verify on the robot, with the operator's approval at each step: a 90 degree turn in place on the ground (does SONIC turn at ~0.35 rad/s with IDLE + facing?), then a 2 m goal (heading weave gone?), then follow at walking pace.

### 12.9 Faster planning and follow: the Go2 improvements ported (2026-12-11, branch `feat/g1-faster-nav`)

Applied on top of 12.8 and the speed/clutter tuning: NeuPAN latency predictor on (0.20 s lag, odometry velocity), a follow
reference speed (0.50 m/s, since 2026-12-15 the G1's top speed; it was 0.50 to 0.60 by distance; down to 0.20 with the person off to a side), the reacquire reach that grows
with the time unseen, and the follow-target mask. Details, what was left out and why: `G1_FOLLOW_GO2_PORT.md`. To judge on
the robot: weave on a 2 m goal, follow with the person stepping aside.

### 12.10 Fifth run: the robot walking by itself, no crane (2026-12-11) - results and limitations

Operator's report of the run with the 12.8 fixes and the later tuning (clearance 0.05, IDLE in-place turn, yaw cap 0.35, bridge 20 Hz, tracker 5 Hz, dynamic mode with a 0.25 s replan, confidence floors 0.6, height band -0.80..+0.30, speed cap 0.6 with NeuPAN reference 0.5). The Go2 latency/follow port (12.9) is on top; the operator reports it tested on the robot, the numbers (weave, follow behaviour) are not recorded here yet.

**What worked on the real robot, walking on its own feet**
- Arming and disarming; SONIC stays in control and standing between missions.
- Find (Florence) followed by a goto: "blue box", reached within 0.03 m.
- A 5 m goto.
- Turn in place (IDLE frame with a moving facing target).
- Follow by track id, in bursts.

**What did not work, or is not verified (limitations)**
- *Follow loses the person* when they leave the camera's 90 degree view or the tracker gives them a new id. The reacquire reach (12.9) helps with the id switch; nothing yet turns the robot toward the side the person left by (the Go2 does it with the mission manager's follow search, which uses `/atomic_move/turn`; the G1 would do it in `g1_follow`).
- *Pose jump:* after the last goto the pose jumped back toward the start spot, probably the Odin relocalization slipping. Not diagnosed.
- *Goto to a robot dog* overshot and circled its goal near the dog; cancelled by the operator.
- *Clutter and stops:* the robot sees a 90 degree wedge only; the floor may leak into the height band when the torso pitches; the SLAM cloud accumulates ghosts. Confidence floors and the height band were changed for this, the effect is not verified.
- *Sway of the chest-mounted Odin while walking* (operator: the robot "stops consistently"). Not measured. What is already compensated: roll and pitch (the `level_frame` node builds `odin1_level` from the Odin's own odometry orientation, and the scan is cut in that frame at the cloud's stamp). What is not: (1) the 0.1 s transform tolerance between the cloud stamp and the odometry; (2) `base_link` hangs off the chest sensor, so torso yaw and lateral swing at gait frequency enter NeuPAN's pose and heading (a pelvis pose from the waist joint angles, or a filter on the planner's pose, would remove it); (3) the sliding map accumulates scans for 8 s, so a small per-scan error smears walls into obstacles; (4) SLAM quality under vibration (possibly the pose jump above). Next step: record odometry, the tilt topic, TF, the raw and levelled scans, `/sliding_map`, `/cmd_vel` and the NeuPAN and bridge status during a walk, then pick the fix from the data.
- *Spoken cues:* not confirmed audibly.
- *Speed:* the 0.6 m/s cap needs the relay cap 0.8 (supervisor restart); live since the restart after 12.9. The default walking speed (NeuPAN `ref_speed`, follow near speed) is 0.5 m/s.
- Still never exercised: backward and sideways walking, the planner timeout, missions much longer than 5 m, the remote e-stop under `zmq_manager` (the Unitree remote does not work in this setup; e-stops: page STOP, the `o` key, `EMERGENCY_STOP.sh`, the hardware e-stop).

