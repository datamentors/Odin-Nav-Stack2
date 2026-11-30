#!/bin/bash
# Go2: stop the Odin1 ROS 2 driver started by start_odin_ros2.sh (SIGINT, up to 15 s, so the USB device is released cleanly).
NAME=odin-ros2
if docker stop "$NAME" >/dev/null 2>&1; then docker rm "$NAME" >/dev/null 2>&1; echo "stopped $NAME"; else echo "$NAME was not running"; fi
