# MERLoc localiser for the Go2 (AGX side)

Camera-only localisation against the place's Gaussian splat. It is one of the localisers the Go2 supervisor can pick
(`dm-voice_robot_demo`, `docs/GO2_NAV_PROVIDERS.md`; contract `docs/GO2_CONTRACT.md` §3c).

**How it works.** The Odin1 driver runs in odometry mode and keeps `odom → base_link`. This node owns `map → odom`.
About three times a second it sends the latest Odin1 image, and the pose it expects, to a GPU service. The service:
1. picks rendered splat references near that pose;
2. matches them with ALIKED + LightGlue;
3. solves the camera pose with PnP.

The relay accepts a fix only when it agrees with odometry, and moves `map → odom` toward it smoothly.

| File | Runs where | What |
|---|---|---|
| `merloc_core.py` | (library) | One frame → camera pose in the map. Shared by the service and the offline replay |
| `merloc_service.py` | AGX host venv or container `odin-gpu`, `127.0.0.1:8760` | Keeps the references and models loaded. `POST /locate` (JPEG, `X-K`, optional `X-Prior`), `GET /health` |
| `merloc_relay.py` | container `odin-agx`, process `localiser` | ROS 1: image + TF in, TF `map → odom` and `/localiser/status` out. The gating rules are in its header |
| `merloc_build.sh` | sim / amax | Packs the assets for one map into `~/odin_test/maps/merloc/<map>/` with `manifest.json` |
| `merloc_replay.py` | sim / amax | Offline check: replays a recording through `merloc_core.py` |
| `../start_localiser_agx.sh merloc <map>`, `../stop_localiser_agx.sh` | AGX | What the supervisor calls (it dispatches by localiser name) |

## Evidence

The robot code was replayed on the 4 Dec Go2 recording (HQ lab, 588 frames, camera only, previous fix as the prior).
Both runs are scored against the same reference track.

| Run | Located | Median | Within 5 cm | Within 25 cm | Time per frame |
|---|---|---|---|---|---|
| Experiment script (`localize.py`, pose retrieval, 1024 keypoints) | 557 | 5.5 cm | 45.1 % | 94.0 % | 66 ms |
| **Robot core (`merloc_replay.py`)** | **556** | **5.5 cm** | **45.7 %** | **93.4 %** | **53 ms** |

Both times are on the sim desktop GPU; the AGX Orin has not been measured. The data and scoring are in
`Datamentors/experiments/merloc-localization`, `results/go2_hq_2026-12-04/replay_robot_core.csv`.

## Before the first robot test

1. **Camera.** The references were rendered for the Go2 front camera at about 0.52 m. The relay reads the Odin1
   image (`/odin1/image/undistorted`), so the references must be re-rendered at the Odin1 camera's height and field of
   view, using `build_refs.py` in the experiment folder.
2. **Size.** `feats_1024.h5` for the dense HQ set is 7.2 GB (28,224 references × 1024 keypoints). Before it goes on
   the AGX: keep only the references along the robot's corridors, or use the 256-keypoint set, or store float16.
3. **`splat_to_map`.** Fit it once from a drive with Odin1 relocalised: `go2_align.py align` with the Odin1 track in
   the map as the reference. Without it, the map frame is the splat frame.
4. **Camera TF frame.** By default the relay uses the image's `frame_id` and needs TF `odom → <that frame>`. Check
   that frame exists on the robot; if not, set `~camera_frame`.
5. **First fix.** It comes from NetVLAD (`global.h5`, needs hloc in the service's venv). Without NetVLAD, give a
   starting pose with `MERLOC_INIT_POSE=x,y,yaw[,z]`.
6. **Dependencies in the service venv:** torch, `lightglue`, opencv, h5py, scipy (plus hloc for NetVLAD).
