#!/usr/bin/env bash
# Hardware-free smoke test of the ROS 2 navigation stack for a robot profile: mock Odin driver +
# ons2_bringup + the profile's bridge (disarmed, nothing is sent) + mission_manager + atomic_move.
# SMOKE_TILT_DEG=N makes the mock Odin sway N degrees (checks the level frame, if the profile has one).
# Checks that the nodes come up and /scan_360 and the NeuPAN action server are alive. Moves nothing.
#
# Inside the ons2-nav image (repo mounted at /ons2, workspace built with scripts/ons2_build_ros2.sh):
#   docker run --rm --network host -v "$PWD":/ons2 ons2-nav:humble-deps bash scripts/ons2_smoke_ros2.sh [robot]
set -euo pipefail

ROBOT="${1:-g1}"
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PROFILE="${REPO_ROOT}/robots/${ROBOT}/robot.yaml"
DISTRO="${ONS2_ROS_DISTRO:-jazzy}"
LOG_DIR="${SMOKE_LOG_DIR:-/tmp/ons2_smoke_${ROBOT}}"
mkdir -p "${LOG_DIR}"
fail() { echo "[smoke][FAIL] $*" >&2; for f in "${LOG_DIR}"/*.log; do echo "--- ${f}"; tail -n 15 "${f}"; done >&2; exit 1; }
[[ -f "${PROFILE}" ]] || fail "no profile ${PROFILE}"

set +u
source "/opt/ros/${DISTRO}/setup.bash"
source "${REPO_ROOT}/ros2_ws/install/setup.bash"
set -u
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-97}" ROS_LOCALHOST_ONLY=1
export PYTHONPATH="${REPO_ROOT}/scripts/lib:${PYTHONPATH:-}"

PIDS=()
cleanup() { for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null || true; done; sleep 2; for p in "${PIDS[@]}"; do kill -9 "$p" 2>/dev/null || true; done; }
trap cleanup EXIT
start() { local name="$1"; shift; "$@" > "${LOG_DIR}/${name}.log" 2>&1 & PIDS+=("$!"); }

LOCAL_PLANNER="$(python3 "${REPO_ROOT}/scripts/lib/robot_profile.py" --local-planner "${PROFILE}")"
GLOBAL_PLANNER="$(python3 "${REPO_ROOT}/scripts/lib/robot_profile.py" --global-planner "${PROFILE}")"
LP_MODE="$(python3 "${REPO_ROOT}/scripts/lib/robot_profile.py" --local-planner-mode "${PROFILE}" "${LOCAL_PLANNER}")"
MISSION_ARGS="$(python3 "${REPO_ROOT}/scripts/lib/robot_profile.py" --mission-args "${PROFILE}" "${LOCAL_PLANNER}" "${GLOBAL_PLANNER}")"

start odin python3 "${REPO_ROOT}/ros2_ws/scripts/mock_odin_driver.py" --motion static --tilt-deg "${SMOKE_TILT_DEG:-0}"
sleep 2
start bringup ros2 launch ons2_bringup bringup.launch.py "profile:=${PROFILE}"
# shellcheck disable=SC2086
start mission ros2 launch mission_manager mission_manager.launch.py local_planner:="${LOCAL_PLANNER}" \
  local_planner_mode:="${LP_MODE}" ${MISSION_ARGS}
start atomic ros2 launch atomic_move atomic_move.launch.py

wait_for() {  # wait_for "<cmd>" "<regex>" <seconds> <what>
  local end=$((SECONDS + $3))
  until eval "$1" 2>/dev/null | grep -Eq "$2"; do
    (( SECONDS < end )) || fail "timeout waiting for $4"
    sleep 1
  done
  echo "[smoke] ok: $4"
}
wait_for "ros2 topic list" '^/scan_360$' 90 "/scan_360 topic (sliding_map)"
wait_for "ros2 node list" '^/sliding_map' 30 "sliding_map node"
if [[ "${LOCAL_PLANNER}" = "neupan" ]]; then
  wait_for "ros2 action list" '^/neupan/nav_path$' 180 "NeuPAN action server"
fi
BRIDGE_PKG="$(python3 - <<PY
import yaml; p = yaml.safe_load(open("${PROFILE}")); print(p.get("bridge", {}).get("ros2", {}).get("package", ""))
PY
)"
if [[ "${BRIDGE_PKG}" = "g1_sonic_nav_bridge" ]]; then
  wait_for "ros2 node list" '^/g1_sonic_nav_bridge$' 30 "g1_sonic_nav_bridge node"
fi
LEVEL="$(python3 -c "
import sys; sys.path.insert(0, '${REPO_ROOT}/scripts/lib')
from robot_profile import load_profile, level_frame_name
print(level_frame_name(load_profile('${PROFILE}')))")"
if [[ -n "${LEVEL}" ]]; then
  wait_for "ros2 node list" '^/level_frame$' 30 "level_frame node"
  # The sensor frame sways (SMOKE_TILT_DEG, default 5 deg in this check) but the level frame must not.
  python3 "${REPO_ROOT}/ros2_ws/scripts/check_level_frame.py" --level "${LEVEL}" \
    --expect-tilt "${SMOKE_TILT_DEG:-0}" > "${LOG_DIR}/level_check.log" 2>&1 || fail "level frame check"
  tail -n 3 "${LOG_DIR}/level_check.log"
  # the whole scan chain must use the level frame, not the swaying sensor frame
  for spec in "/pc_to_scan target_frame" "/sliding_map_node base_frame"; do
    set -- ${spec}
    wait_for "ros2 param get $1 $2" "${LEVEL}" 30 "$1 $2 = ${LEVEL}"
  done
fi
timeout 15 ros2 topic echo --once /scan_360 > "${LOG_DIR}/scan_360.out" 2>&1 || fail "no /scan_360 message"
echo "[smoke] ok: /scan_360 message received"
if [[ -n "${LEVEL}" ]]; then
  FRAME="$(timeout 15 ros2 topic echo --once --field header.frame_id /scan_360 2>/dev/null | head -n1 | tr -d "'\" ")"
  [[ "${FRAME}" = "${LEVEL}" ]] || fail "/scan_360 is in frame '${FRAME}', expected ${LEVEL}"
  echo "[smoke] ok: /scan_360 is in ${LEVEL}"
fi
echo "[smoke] PASSED (${ROBOT}, ${DISTRO})"
# SMOKE_HOLD_SEC=N keeps the stack up N more seconds (to measure CPU/RAM from outside).
if [[ "${SMOKE_HOLD_SEC:-0}" -gt 0 ]]; then echo "[smoke] holding ${SMOKE_HOLD_SEC}s"; sleep "${SMOKE_HOLD_SEC}"; fi
