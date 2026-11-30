#!/bin/bash
# Go2: start the Odin1 ROS 2 driver (container odin-ros2) with the site config and maps of the ROS 1 setup.
#   go2_agx/ros2/driver/start_odin_ros2.sh          stop: go2_agx/ros2/driver/stop_odin_ros2.sh
# It handles what the first run on the Go2 found (30 Nov 2026):
#   - the driver ignores its config_file parameter and reads config/control_command.yaml of its source folder: the site
#     config is mounted there, and over the installed copy (the depth node's parameters come from that one);
#   - --ipc host: Fast DDS hands big messages (the 8 MB depth image) to other processes through shared memory. Without it,
#     nodes in other containers receive no depth image at all. Every container that uses the depth image needs it too;
#   - the first open of the Odin1 often fails ("Open device failed"): one retry after 10 s, as start_odin_agx.sh does;
#   - only one driver can use the Odin1: it refuses while the ROS 1 driver (container odin-agx) runs.
# Settings (environment): ODIN_CONFIG (default ~/odin_test/control_command_agx.yaml), ODIN_MAPS (default
#   ~/odin_test/maps/relocalization), ROS_DOMAIN_ID (default 42), ODIN_IMAGE (default odin-ros2-driver:humble).
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
NAME=odin-ros2
IMAGE=${ODIN_IMAGE:-odin-ros2-driver:humble}
CONFIG=${ODIN_CONFIG:-$HOME/odin_test/control_command_agx.yaml}
MAPS=${ODIN_MAPS:-$HOME/odin_test/maps/relocalization}
DOMAIN=${ROS_DOMAIN_ID:-42}
SRC=/ws/src/odin_ros_driver/config/control_command.yaml
SHARE=/ws/install/odin_ros_driver/share/odin_ros_driver/config/control_command.yaml

running() { [ "$(docker inspect -f '{{.State.Running}}' "$1" 2>/dev/null)" = true ]; }
running odin-agx && { echo "odin-agx (ROS 1 driver) holds the Odin1: stop it first (~/odin_test/stop_odin_agx.sh)"; exit 1; }
[ -f "$CONFIG" ] || { echo "no config $CONFIG"; exit 1; }
docker image inspect "$IMAGE" >/dev/null 2>&1 || { echo "no image $IMAGE: build it (go2_agx/ros2/driver/Dockerfile)"; exit 1; }

start() {
  docker rm -f $NAME >/dev/null 2>&1
  docker run -d --init --name $NAME --network host --ipc host --privileged --stop-signal SIGINT --stop-timeout 15 \
    -v /dev/bus/usb:/dev/bus/usb -v "$CONFIG":$SRC:ro -v "$CONFIG":$SHARE:ro \
    -v "$MAPS":/opt/odin/maps/relocalization:ro -v "$HERE/odin1_headless.launch.py":/odin1_headless.launch.py:ro \
    -e ROS_DOMAIN_ID="$DOMAIN" \
    "$IMAGE" bash -c "source /opt/ros/humble/setup.bash && source /ws/install/setup.bash && exec ros2 launch /odin1_headless.launch.py" \
    >/dev/null
}
wait_log() {   # $1 pattern, $2 seconds: prints the first matching text
  local i m
  for i in $(seq 1 "$2"); do
    sleep 1
    m=$(docker logs $NAME 2>&1 | grep -m1 -oE "$1") && { echo "$m"; return 0; }
    running $NAME || return 1
  done
  return 1
}

READY="Device ready and streams activated"
r=""
for attempt in 1 2; do
  echo "starting $NAME (attempt $attempt)"
  start
  r=$(wait_log "$READY|Open device failed" 45) || r=""
  [ "$r" = "$READY" ] && break
  echo "the Odin1 did not answer (${r:-no answer in 45 s}): stopping it"
  docker stop $NAME >/dev/null 2>&1
  [ $attempt = 1 ] && { echo "retrying in 10 s"; sleep 10; }
done
[ "$r" = "$READY" ] || { echo "FAILED: docker logs $NAME"; exit 1; }
echo "driver ready (DDS domain $DOMAIN)"
if grep -qE '^\s*custom_map_mode:\s*2' "$CONFIG"; then
  if wait_log "relocalization success" 60 >/dev/null; then echo "relocalized"
  else echo "WARNING: not relocalized yet (the Odin1 must be inside the mapped area; moving it gently helps)"; fi
fi
