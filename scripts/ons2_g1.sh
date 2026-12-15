#!/usr/bin/env bash
# Start/stop the ONS2 navigation stack for the G1 in the ons2-nav Docker image (host network).
#   scripts/ons2_g1.sh start [--mock-odin] [--map=NAME] [--tilt-deg=N] [--build] [--perception [--no-florence]] [--foxglove]
#   --perception also starts the object detection nodes, the tracks and the semantic map (the model services run in their own container:
#   scripts/ons2_g1_perception.sh start). ONS2_PERCEPTION_DIR (default ~/.cache/ons2_g1/perception) holds calib.yaml and odin-perception/.
#   ONS2_PERSON_REID_DIR (default ../dm-voice_robot_demo/packages/person_reid) is mounted for person Re-ID (/person_reid/target).
#   With --map=NAME the Odin driver must be relocalizing on the same map first: ODIN_MAPS=<folder of NAME.bin> scripts/ons2_g1_odin.sh start --map=NAME
#   scripts/ons2_g1.sh stop | status | logs [N]
# The container is named ons2-g1. Everything in it runs on ROS domain 97 on loopback, the bridge starts
# DISARMED and sends nothing to SONIC. --build (re)builds the workspace first. The real Odin driver is its own
# container (scripts/ons2_g1_odin.sh start, ROS_DOMAIN_ID=97).
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
NAME="${ONS2_G1_CONTAINER:-ons2-g1}"
IMAGE="${ONS2_IMAGE:-ons2-nav:humble-deps}"
cmd="${1:-}"; shift || true

# Run as the invoking user so the build output in the repo is not root-owned (HOME: colcon/ROS write logs).
USER_ARGS=(--user "$(id -u):$(id -g)" -e HOME=/tmp)
# ONS2_CPUSET=0-3 keeps the build/stack on those cores (a robot that also runs other services).
[[ -n "${ONS2_CPUSET:-}" ]] && USER_ARGS+=(--cpuset-cpus "${ONS2_CPUSET}")

running() { [[ "$(docker inspect -f '{{.State.Running}}' "${NAME}" 2>/dev/null || true)" = "true" ]]; }

case "${cmd}" in
  start)
    running && { echo "[ons2_g1] already running (${NAME})"; exit 0; }
    BUILD=0; ARGS=(); PERC=0; MOUNTS=()
    for a in "$@"; do
      case "$a" in
        --build) BUILD=1 ;;
        --perception) PERC=1; ARGS+=("$a") ;;
        *) ARGS+=("$a") ;;
      esac
    done
    if (( PERC )); then
      PDIR="${ONS2_PERCEPTION_DIR:-${HOME}/.cache/ons2_g1/perception}"
      [[ -f "${PDIR}/calib.yaml" ]] && MOUNTS+=(-v "${PDIR}/calib.yaml":/calib.yaml:ro)
      [[ -d "${PDIR}/odin-perception" ]] && MOUNTS+=(-v "${PDIR}/odin-perception":/opt/odin-perception:ro)
      # person Re-ID (follow a named person): the person_reid package of dm-voice_robot_demo (its OSNet weights ship with it); the
      # detector runs it with OpenCV's dnn, so nothing is installed. Without it the detector says so when a target arrives.
      RDIR="${ONS2_PERSON_REID_DIR:-${REPO_ROOT}/../dm-voice_robot_demo/packages/person_reid}"
      [[ -d "${RDIR}" ]] && MOUNTS+=(-v "$(cd "${RDIR}" && pwd)":/opt/person_reid_pkg/person_reid:ro)
      [[ -d "${REPO_ROOT}/ros2_ws/install/go2_agx_ros2" ]] || BUILD=1
    fi
    docker image inspect "${IMAGE}" >/dev/null 2>&1 || { echo "[ons2_g1][FAIL] no image ${IMAGE} (docker/Dockerfile.ros2-nav)" >&2; exit 1; }
    if (( BUILD )) || [[ ! -f "${REPO_ROOT}/ros2_ws/install/setup.bash" ]]; then
      echo "[ons2_g1] building the workspace"
      docker run --rm --network host "${USER_ARGS[@]}" -e ONS2_BUILD_PERCEPTION="${PERC}" -v "${REPO_ROOT}":/ons2 "${IMAGE}" bash scripts/ons2_build_ros2.sh
    fi
    docker rm -f "${NAME}" >/dev/null 2>&1 || true
    docker run -d --init --name "${NAME}" --network host --ipc host --stop-signal SIGINT --stop-timeout 20 "${USER_ARGS[@]}" \
      -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-97}" -e ROS_LOCALHOST_ONLY="${ONS2_ROS_LOCALHOST_ONLY:-1}" -e ONS2_G1_ENABLE_OUTPUT="${ONS2_G1_ENABLE_OUTPUT:-0}" "${MOUNTS[@]}" -v "${REPO_ROOT}":/ons2 "${IMAGE}" \
      bash scripts/ons2_g1_stack.sh "${ARGS[@]}" >/dev/null
    echo "[ons2_g1] started ${NAME} (${ARGS[*]:-real Odin, mapless}); logs: scripts/ons2_g1.sh logs"
    ;;
  stop)
    docker stop "${NAME}" >/dev/null 2>&1 && echo "[ons2_g1] stopped" || echo "[ons2_g1] not running"
    docker rm -f "${NAME}" >/dev/null 2>&1 || true
    ;;
  status)
    if running; then echo "running"; else echo "stopped"; exit 1; fi
    ;;
  logs)
    docker logs --tail "${1:-60}" "${NAME}" 2>&1
    ;;
  *)
    echo "usage: $0 start [--mock-odin] [--map=NAME] [--tilt-deg=N] [--build] [--perception [--no-florence]] [--foxglove] [--rosbridge-port=N] | stop | status | logs [N]" >&2
    exit 2
    ;;
esac
