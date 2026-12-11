#!/usr/bin/env bash
# The ONS2 navigation stack for the G1, run INSIDE the ons2-nav container (repo mounted at /ons2, workspace
# built with scripts/ons2_build_ros2.sh). Started by scripts/ons2_g1.sh; can also be run by hand:
#   docker run --rm --network host --ipc host -v "$PWD":/ons2 ons2-nav:humble-deps bash scripts/ons2_g1_stack.sh --mock-odin
#
# Starts, in order: [mock Odin] -> map->odom TF (mapless; with --map it waits for the driver's relocalization TF) -> map_server -> ons2_bringup (profile g1: scan chain,
# level frame, planners, g1_sonic_nav_bridge DISARMED, sends nothing) -> mission_manager -> atomic_move ->
# robot_pose_publisher -> node_health_monitor (safety gate) -> rosbridge (:9090). The Odin driver is a separate
# container (scripts/ons2_g1_odin.sh start) unless --mock-odin.
#
#   --mock-odin       simulated Odin (static pose; --tilt-deg N sways the torso) instead of the real driver
#   --map=NAME        navigation map ros2_ws/src/map_planner/maps/NAME.yaml (default: empty = mapless)
#   --tilt-deg=N      mock only
#   --foxglove        foxglove_bridge on 127.0.0.1:8765 (view it through an SSH tunnel: ssh -L 8765:127.0.0.1:8765 <robot>)
#   --perception      object detection (YOLO), tracks, semantic map; Florence-2 unless --no-florence. Needs the model
#                     services (scripts/ons2_g1_perception.sh start). Topics: /yolo_detections_3d, /tracks, /semantic_map/*
#   --rosbridge-port=N (default 9090)
# ONS2_G1_ENABLE_OUTPUT=1 lets the bridge send planner frames to the robot (motion server relay) once armed; default: it only counts.
set -uo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# Semantic map: a detection has to repeat 8 times before the object counts as tracked, and it is forgotten 60 s after
# it was last seen (the tracker's defaults, 3 and 900 s, suit the Go2).
TRACK_MIN_HITS=8 TRACK_TTL_S=60
# Follow (the supervisor's nav follow): tracks are published 5 times a second, and a moving goal is replanned every 0.25 s
# in the mission manager's dynamic mode (Go2: 2 Hz tracks, 0.5 s).
TRACK_RATE_HZ=5.0 DYNAMIC_REPLAN_SEC=0.25
# Detector and tracker confidence floors (Go2: 0.25 / 0.3): the G1 saw ties, knives and scissors at 0.3-0.45 in the
# semantic map. People come in at 0.9+; Florence finds are 0.8, so they pass. Raised 0.5 -> 0.6 after the second walking test.
CONF_THRES=0.6 TRACK_MIN_CONF=0.6
LOG_DIR="${ONS2_LOG_DIR:-/tmp/ons2_g1}"
MOCK=0 MAP_NAME="empty" TILT=0 RB_PORT=9090 PERCEPTION=0 FLORENCE=true FOXGLOVE=0
for a in "$@"; do
  case "$a" in
    --mock-odin) MOCK=1 ;;
    --map=*) MAP_NAME="${a#--map=}" ;;
    --tilt-deg=*) TILT="${a#--tilt-deg=}" ;;
    --perception) PERCEPTION=1 ;;
    --foxglove) FOXGLOVE=1 ;;
    --no-florence) FLORENCE=false ;;
    --rosbridge-port=*) RB_PORT="${a#--rosbridge-port=}" ;;
    *) echo "[ons2_g1_stack][FAIL] unknown argument $a" >&2; exit 2 ;;
  esac
done
[[ "${MAP_NAME}" =~ ^[A-Za-z0-9_.-]+$ ]] || { echo "[ons2_g1_stack][FAIL] bad map name" >&2; exit 2; }
mkdir -p "${LOG_DIR}"

PROFILE="${REPO_ROOT}/robots/g1/robot.yaml"
MAP_YAML="${REPO_ROOT}/ros2_ws/src/map_planner/maps/${MAP_NAME}.yaml"
[[ -f "${MAP_YAML}" ]] || { echo "[ons2_g1_stack][FAIL] map ${MAP_YAML} not found" >&2; exit 2; }
DISTRO="${ONS2_ROS_DISTRO:-humble}"
set +u
source "/opt/ros/${DISTRO}/setup.bash"
source "${REPO_ROOT}/ros2_ws/install/setup.bash"
set -u
# Own domain, off the robot's domain 0 (media gateway, foxglove); loopback only (host network, no LAN traffic).
# The ons2-nav image defaults to ROS_LOCALHOST_ONLY=0, which must not leak in: the Odin driver container is loopback-only,
# and a stack on all interfaces only half-discovers it (/odin1/* topics invisible, /scan_360 never appears). Override with
# ONS2_ROS_LOCALHOST_ONLY=0 only if the driver also runs that way.
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-97}" ROS_LOCALHOST_ONLY="${ONS2_ROS_LOCALHOST_ONLY:-1}"
export PYTHONPATH="${REPO_ROOT}/scripts/lib:${PYTHONPATH:-}"

log() { echo "[ons2_g1_stack] $*"; }
PIDS=()
cleanup() {
  log "stopping"
  for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null || true; done
  sleep 3
  for p in "${PIDS[@]}"; do kill -9 "$p" 2>/dev/null || true; done
}
trap cleanup EXIT
trap "exit 143" INT TERM   # cleanup runs once, from the EXIT trap
start() { local n="$1"; shift; "$@" > "${LOG_DIR}/${n}.log" 2>&1 & PIDS+=("$!"); log "started ${n} (pid $!)"; }
wait_for() {  # wait_for "<cmd>" "<regex>" <seconds> <what>
  local end=$((SECONDS + $3))
  until eval "$1" 2>/dev/null | grep -Eq "$2"; do
    (( SECONDS < end )) || { log "FAIL: timeout waiting for $4"; exit 1; }
    sleep 1
  done
  log "ok: $4"
}

LP="$(python3 "${REPO_ROOT}/scripts/lib/robot_profile.py" --local-planner "${PROFILE}")"
GP="$(python3 "${REPO_ROOT}/scripts/lib/robot_profile.py" --global-planner "${PROFILE}")"
LP_MODE="$(python3 "${REPO_ROOT}/scripts/lib/robot_profile.py" --local-planner-mode "${PROFILE}" "${LP}")"
MISSION_ARGS="$(python3 "${REPO_ROOT}/scripts/lib/robot_profile.py" --mission-args "${PROFILE}" "${LP}" "${GP}")"
NEUPAN_CFG="$(python3 "${REPO_ROOT}/scripts/lib/robot_profile.py" --neupan-config "${PROFILE}")"
NAV_MODE="replan_periodic"; REPLAN="2.0"
# The bridge only counts frames unless this is asked for explicitly (and then it still starts DISARMED).
BRIDGE_OUTPUT=false; [[ "${ONS2_G1_ENABLE_OUTPUT:-0}" = 1 ]] && BRIDGE_OUTPUT=true

if [[ "${MOCK}" -eq 1 ]]; then
  start odin python3 "${REPO_ROOT}/ros2_ws/scripts/mock_odin_driver.py" --motion static --tilt-deg "${TILT}"
  sleep 3
else
  log "real Odin: expecting the driver container (odin-ros2-g1, scripts/ons2_g1_odin.sh) on domain ${ROS_DOMAIN_ID}"
  wait_for "ros2 topic list" '^/odin1/odometry$' 120 "Odin odometry"
  # Mapless: no relocalization; an identity map->odom stands in for it (the mock already publishes one)
  if [[ "${MAP_NAME}" = "empty" ]]; then
    start map_odom_tf ros2 run tf2_ros static_transform_publisher --x 0 --y 0 --z 0 --qx 0 --qy 0 --qz 0 --qw 1 \
      --frame-id map --child-frame-id odom
  else
    # Relocalized: the driver publishes map->odom itself once it recognises the place (scripts/ons2_g1_odin.sh start --map=NAME)
    log "map ${MAP_NAME}: waiting for TF map->odom from the Odin driver (it must run with --map=${MAP_NAME}, inside the mapped area)"
    wait_for "bash -c 'o=\$(timeout 4 ros2 run tf2_ros tf2_echo map odom 2>&1); echo \"\$o\"'" 'At time' 150 "TF map->odom (relocalization)"
  fi
fi

start map_server bash -c "ros2 run nav2_map_server map_server --ros-args -p yaml_filename:=${MAP_YAML} -p topic_name:=map -p frame_id:=map & \
  sleep 3; until ros2 lifecycle set /map_server configure && ros2 lifecycle set /map_server activate; do sleep 2; done; wait"
start bringup ros2 launch ons2_bringup bringup.launch.py "profile:=${PROFILE}" "global_planner:=${GP}" "local_planner:=${LP}" \
  "neupan_config:=${NEUPAN_CFG}" "navigation_mode:=${NAV_MODE}" "periodic_replan_sec:=${REPLAN}" "bridge_output:=${BRIDGE_OUTPUT}"
wait_for "ros2 topic list" '^/scan_360$' 90 "/scan_360 (sliding_map)"
wait_for "ros2 node list" '^/g1_sonic_nav_bridge$' 30 "g1_sonic_nav_bridge (disarmed)"
if [[ "${LP}" = "neupan" ]]; then wait_for "ros2 action list" '^/neupan/nav_path$' 240 "NeuPAN action server"; fi
# shellcheck disable=SC2086
start mission ros2 launch mission_manager mission_manager.launch.py "navigation_mode:=${NAV_MODE}" \
  "periodic_replan_sec:=${REPLAN}" "local_planner:=${LP}" "local_planner_mode:=${LP_MODE}" enable_dynamic_mode:=true "dynamic_replan_cooldown_sec:=${DYNAMIC_REPLAN_SEC}" ${MISSION_ARGS}
start atomic ros2 launch atomic_move atomic_move.launch.py
start pose python3 "${REPO_ROOT}/ros2_ws/scripts/robot_pose_publisher.py"
start health python3 "${REPO_ROOT}/ros2_ws/scripts/node_health_monitor.py"
if [[ "${PERCEPTION}" -eq 1 ]]; then
  # No command bridge (its go/follow commands start missions) and no cloud events: detection, tracks and the semantic map only.
  # camera_0 = the driver's dynamic optical camera pose (odom -> camera_0; z forward, x right): the frame the detections are in.
  CALIB=none; [[ -f /calib.yaml ]] && CALIB=/calib.yaml
  FRAME_SERVER=false; [[ "${FLORENCE}" = true && -d /opt/odin-perception ]] && FRAME_SERVER=true
  start perception ros2 launch go2_agx_ros2 go2_agx_perception.launch.py rgb_topic:=/odin1/image/undistorted \
    depth_topic:=/odin1/depth_img_competetion camera_frame:=camera_0 "calib_file:=${CALIB}" cmd_bridge:=false cloud:=false lidar_depth:=true \
    "florence:=${FLORENCE}" tracks:=true "track_min_hits:=${TRACK_MIN_HITS}" "track_ttl_s:=${TRACK_TTL_S}" "track_rate_hz:=${TRACK_RATE_HZ}" "conf_thres:=${CONF_THRES}" "track_min_conf:=${TRACK_MIN_CONF}" "frame_server:=${FRAME_SERVER}" odin_perception_dir:=/opt/odin-perception "log_dir:=${LOG_DIR}"
fi
if [[ "${FOXGLOVE}" -eq 1 ]]; then
  start foxglove ros2 run foxglove_bridge foxglove_bridge --ros-args -p address:=127.0.0.1 -p port:=8765 -p send_buffer_limit:=200000000
fi
start rosbridge ros2 run rosbridge_server rosbridge_websocket --ros-args -p port:="${RB_PORT}" -p max_message_size:=100000000 \
  -p address:=127.0.0.1
wait_for "bash -c 'echo > /dev/tcp/127.0.0.1/${RB_PORT} && echo open'" 'open' 60 "rosbridge on 127.0.0.1:${RB_PORT}"
if [[ "${BRIDGE_OUTPUT}" = true ]]; then
  log "READY (map=${MAP_NAME}, ${GP}+${LP}, domain ${ROS_DOMAIN_ID}); bridge is DISARMED, but its OUTPUT IS ENABLED: once armed it sends walking commands to the robot"
else
  log "READY (map=${MAP_NAME}, ${GP}+${LP}, domain ${ROS_DOMAIN_ID}); bridge is DISARMED and sends nothing"
fi
# Stay up while the children live; the first one to die ends the stack (nothing restarts it yet).
wait -n "${PIDS[@]}"
log "a process exited: $(for p in "${PIDS[@]}"; do kill -0 "$p" 2>/dev/null || echo -n "$p "; done)"
exit 1
