#!/usr/bin/env bash
# The Odin1 driver for the G1, in its own container (odin-ros2-g1, host network, ROS domain 97, loopback only).
#   scripts/ons2_g1_odin.sh build|start|stop|status|logs [N]
# Sensor only: it never touches the robot's actuators. The navigation stack (scripts/ons2_g1.sh start, WITHOUT --mock-odin)
# waits for /odin1/odometry from this container.
#   build   image odin-ros2-driver:humble from the odin_ros_driver submodule (go2_agx/ros2/driver/Dockerfile; ~15 min on an Orin NX)
#   start   mounts robots/g1/odin/control_command_odom.yaml over the driver's config (it ignores its config_file parameter),
#           the headless launch file, and the USB bus; waits for "Device ready and streams activated" (one retry: the first
#           open of the Odin1 often fails). Only one driver can hold the Odin1.
# Settings: ODIN_IMAGE, ODIN_CONFIG, ODIN_MAPS (empty dir mounted as the maps folder), ROS_DOMAIN_ID (97), ONS2_CPUSET (build).
# USB access: the container gets the USB bus and a cgroup rule for it, not --privileged (ODIN_PRIVILEGED=1 adds it back).
set -u
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
NAME=odin-ros2-g1
IMAGE="${ODIN_IMAGE:-odin-ros2-driver:humble}"
CONFIG="${ODIN_CONFIG:-${REPO_ROOT}/robots/g1/odin/control_command_odom.yaml}"
MAPS="${ODIN_MAPS:-${HOME}/.cache/ons2_g1/odin_maps}"
DOMAIN="${ROS_DOMAIN_ID:-97}"
HERE="${REPO_ROOT}/go2_agx/ros2/driver"
SRC=/ws/src/odin_ros_driver/config/control_command.yaml
SHARE=/ws/install/odin_ros_driver/share/odin_ros_driver/config/control_command.yaml
READY="Device ready and streams activated"

running() { [ "$(docker inspect -f '{{.State.Running}}' "$1" 2>/dev/null)" = true ]; }
fail() { echo "[ons2_g1_odin][FAIL] $*" >&2; exit 1; }

wait_log() {   # $1 pattern, $2 seconds: prints the first matching text
  local i m
  for i in $(seq 1 "$2"); do
    sleep 1
    m=$(docker logs "${NAME}" 2>&1 | grep -m1 -oE "$1") && { echo "$m"; return 0; }
    running "${NAME}" || return 1
  done
  return 1
}

run_container() {
  # Bind-mount the bus directory (not --device): --device copies the nodes that exist at start, so after the Odin
  # re-enumerates (USB glitch, firmware self-restart) the driver would never see its new node. The cgroup rule
  # allows access to those later nodes (USB devices are char major 189).
  local usb=(-v /dev/bus/usb:/dev/bus/usb --device-cgroup-rule 'c 189:* rmw')
  [ "${ODIN_PRIVILEGED:-0}" = 1 ] && usb=(--privileged -v /dev/bus/usb:/dev/bus/usb)
  docker rm -f "${NAME}" >/dev/null 2>&1
  docker run -d --init --name "${NAME}" --network host --ipc host --stop-signal SIGINT --stop-timeout 15 "${usb[@]}" \
    -v "${CONFIG}":${SRC}:ro -v "${CONFIG}":${SHARE}:ro -v "${MAPS}":/opt/odin/maps/relocalization:ro \
    -v "${HERE}/odin1_headless.launch.py":/odin1_headless.launch.py:ro \
    -e ROS_DOMAIN_ID="${DOMAIN}" -e ROS_LOCALHOST_ONLY="${ONS2_ROS_LOCALHOST_ONLY:-1}" \
    "${IMAGE}" bash -c "source /opt/ros/humble/setup.bash && source /ws/install/setup.bash && exec ros2 launch /odin1_headless.launch.py" >/dev/null
}

case "${1:-status}" in
  build)
    [ -f "${REPO_ROOT}/ros2_ws/src/odin_ros_driver/package_ros2.xml" ] || fail "submodule missing: git submodule update --init ros2_ws/src/odin_ros_driver"
    cpus=(); [ -n "${ONS2_CPUSET:-}" ] && cpus=(--cpuset-cpus "${ONS2_CPUSET}")
    DOCKER_BUILDKIT=0 docker build --network host "${cpus[@]}" -f "${HERE}/Dockerfile" -t "${IMAGE}" "${REPO_ROOT}/ros2_ws/src/odin_ros_driver"
    ;;
  start)
    [ -f "${CONFIG}" ] || fail "no config ${CONFIG}"
    docker image inspect "${IMAGE}" >/dev/null 2>&1 || fail "no image ${IMAGE}: scripts/ons2_g1_odin.sh build"
    for other in odin-agx odin-ros2; do running "${other}" && fail "${other} holds the Odin1: stop it first"; done
    mkdir -p "${MAPS}"
    r=""
    for attempt in 1 2; do
      echo "[ons2_g1_odin] starting ${NAME} (attempt ${attempt})"
      run_container || fail "docker run failed"
      r=$(wait_log "${READY}|Open device failed" 45) || r=""
      [ "${r}" = "${READY}" ] && break
      echo "[ons2_g1_odin] the Odin1 did not answer (${r:-no answer in 45 s}): stopping it"
      docker stop "${NAME}" >/dev/null 2>&1
      [ "${attempt}" = 1 ] && { echo "[ons2_g1_odin] retrying in 10 s"; sleep 10; }
    done
    [ "${r}" = "${READY}" ] || fail "no driver: docker logs ${NAME}"
    echo "[ons2_g1_odin] driver ready (DDS domain ${DOMAIN}, loopback only)"
    ;;
  stop) docker stop "${NAME}" >/dev/null 2>&1; docker rm "${NAME}" >/dev/null 2>&1; echo "[ons2_g1_odin] stopped" ;;
  status) running "${NAME}" && echo "running" || { echo "stopped"; exit 1; } ;;
  logs) docker logs --tail "${2:-50}" "${NAME}" 2>&1 ;;
  *) echo "usage: $0 build|start|stop|status|logs [N]" >&2; exit 2 ;;
esac
