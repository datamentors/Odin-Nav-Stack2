#!/usr/bin/env bash
# The Odin1 driver for the G1, in its own container (odin-ros2-g1, host network, ROS domain 97, loopback only).
#   scripts/ons2_g1_odin.sh build|start [--map=NAME]|stop|status|logs [N]
# Sensor only: it never touches the robot's actuators. The navigation stack (scripts/ons2_g1.sh start, WITHOUT --mock-odin)
# waits for /odin1/odometry from this container.
#   build   image odin-ros2-driver:humble from the odin_ros_driver submodule (go2_agx/ros2/driver/Dockerfile; ~15 min on an Orin NX)
#   start   mounts robots/g1/odin/control_command_odom.yaml over the driver's config (it ignores its config_file parameter),
#           the headless launch file, and the USB bus; waits for "Device ready and streams activated" (one retry: the first
#           open of the Odin1 often fails). Only one driver can hold the Odin1.
#   start --map=NAME  relocalizes against the Odin map ${ODIN_MAPS}/NAME.bin (custom_map_mode 2, on a generated copy of the config):
#           the driver then publishes TF map->odom once it recognises the place ("relocalization success"). The Odin must be inside
#           the mapped area; ODIN_INIT_POS ("x y z qx qy qz qw" in the map frame) tells it roughly where, ODIN_SEARCH_RADIUS (m,
#           default 10) and ODIN_MAX_ROT_DEG (default 180) how far off that guess may be. Pair with `ons2_g1.sh start --map=NAME`.
# Settings: ODIN_IMAGE, ODIN_CONFIG, ODIN_MAPS (folder of NAME.bin maps, mounted read-only; default ~/.cache/ons2_g1/odin_maps),
#           ROS_DOMAIN_ID (97), ONS2_CPUSET (build), ONS2_ROS_LOCALHOST_ONLY (1).
# USB access: the container gets the USB bus and a cgroup rule for it, not --privileged (ODIN_PRIVILEGED=1 adds it back).
set -u
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
NAME=odin-ros2-g1
IMAGE="${ODIN_IMAGE:-odin-ros2-driver:humble}"
CONFIG="${ODIN_CONFIG:-${REPO_ROOT}/robots/g1/odin/control_command_odom.yaml}"
MAPS="${ODIN_MAPS:-${HOME}/.cache/ons2_g1/odin_maps}"
RUN_DIR="${HOME}/.cache/ons2_g1"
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
    -v "${RUN_CONFIG}":${SRC}:ro -v "${RUN_CONFIG}":${SHARE}:ro -v "${MAPS}":/opt/odin/maps/relocalization:ro \
    -v "${HERE}/odin1_headless.launch.py":/odin1_headless.launch.py:ro \
    -e ROS_DOMAIN_ID="${DOMAIN}" -e ROS_LOCALHOST_ONLY="${ONS2_ROS_LOCALHOST_ONLY:-1}" \
    "${IMAGE}" bash -c "source /opt/ros/humble/setup.bash && source /ws/install/setup.bash && exec ros2 launch /odin1_headless.launch.py" >/dev/null
}

# The config the container gets: the profile's as is, or (--map=NAME) a copy in relocalization mode.
prepare_config() {   # $1 map name or ""; sets RUN_CONFIG and RELOC
  RUN_CONFIG="${CONFIG}" RELOC=0
  [ -n "$1" ] || return 0
  [[ "$1" =~ ^[A-Za-z0-9_.-]+$ ]] || fail "bad map name '$1'"
  [ -f "${MAPS}/$1.bin" ] || fail "no relocalization map ${MAPS}/$1.bin (set ODIN_MAPS to the folder that holds it)"
  RUN_CONFIG="${RUN_DIR}/control_command_reloc.yaml" RELOC=1
  mkdir -p "${RUN_DIR}" && cp "${CONFIG}" "${RUN_CONFIG}" || fail "cannot write ${RUN_CONFIG}"
  sed -i -E "s|^([[:space:]]*custom_map_mode:)[[:space:]]*[0-2]|\1 2|" "${RUN_CONFIG}"
  sed -i -E "s|^([[:space:]]*relocalization_map_abs_path:).*|\1 \"/opt/odin/maps/relocalization/$1.bin\"|" "${RUN_CONFIG}"
  sed -i -E "s|^([[:space:]]*custom_init_pose_search_radius:)[[:space:]]*[0-9.]+|\1 ${ODIN_SEARCH_RADIUS:-10.0}|" "${RUN_CONFIG}"
  sed -i -E "s|^([[:space:]]*custom_init_pose_max_rot_deg:)[[:space:]]*[0-9.]+|\1 ${ODIN_MAX_ROT_DEG:-180.0}|" "${RUN_CONFIG}"
  if [ -n "${ODIN_INIT_POS:-}" ]; then
    [[ "${ODIN_INIT_POS}" =~ ^(-?[0-9.]+[[:space:]]+){6}-?[0-9.]+$ ]] || fail "ODIN_INIT_POS needs 7 numbers: x y z qx qy qz qw"
    sed -i -E "s|^([[:space:]]*custom_init_pos:).*|\1 [${ODIN_INIT_POS// /, }]|" "${RUN_CONFIG}"
  fi
  grep -Eq "^[[:space:]]*custom_map_mode:[[:space:]]*2" "${RUN_CONFIG}" && grep -q "/opt/odin/maps/relocalization/$1.bin" "${RUN_CONFIG}" \
    || fail "could not switch ${RUN_CONFIG} to relocalization mode"
}

case "${1:-status}" in
  build)
    [ -f "${REPO_ROOT}/ros2_ws/src/odin_ros_driver/package_ros2.xml" ] || fail "submodule missing: git submodule update --init ros2_ws/src/odin_ros_driver"
    cpus=(); [ -n "${ONS2_CPUSET:-}" ] && cpus=(--cpuset-cpus "${ONS2_CPUSET}")
    DOCKER_BUILDKIT=0 docker build --network host "${cpus[@]}" -f "${HERE}/Dockerfile" -t "${IMAGE}" "${REPO_ROOT}/ros2_ws/src/odin_ros_driver"
    ;;
  start)
    MAP_ARG=""; [[ "${2:-}" == --map=* ]] && MAP_ARG="${2#--map=}"
    [ -f "${CONFIG}" ] || fail "no config ${CONFIG}"
    prepare_config "${MAP_ARG}"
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
    if [ "${RELOC}" = 1 ]; then
      if wait_log "relocalization success" 90 >/dev/null; then echo "[ons2_g1_odin] relocalized on ${MAP_ARG}"
      else echo "[ons2_g1_odin] WARNING: not relocalized on ${MAP_ARG} yet (the Odin must be inside the mapped area; give ODIN_INIT_POS, or move the sensor gently)"; fi
    fi
    ;;
  stop) docker stop "${NAME}" >/dev/null 2>&1; docker rm "${NAME}" >/dev/null 2>&1; echo "[ons2_g1_odin] stopped" ;;
  status) running "${NAME}" && echo "running" || { echo "stopped"; exit 1; } ;;
  logs) docker logs --tail "${2:-50}" "${NAME}" 2>&1 ;;
  *) echo "usage: $0 build | start [--map=NAME] | stop | status | logs [N]" >&2; exit 2 ;;
esac
