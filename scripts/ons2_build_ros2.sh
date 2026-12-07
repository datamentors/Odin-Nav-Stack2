#!/usr/bin/env bash
# Build the ONS2 ROS 2 workspace for the distro in $ONS2_ROS_DISTRO (default: jazzy, as the SW01 scripts).
# Only the navigation packages (not the Odin driver, not the SDK-specific bridges); override with
# ONS2_ROS2_PACKAGES="pkg1 pkg2". Parallelism is capped (-j2) because the compilers run out of memory on
# 8-16 GB boards with more.
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DISTRO="${ONS2_ROS_DISTRO:-jazzy}"
[[ -f "/opt/ros/${DISTRO}/setup.bash" ]] || { echo "[ons2_build_ros2][FAIL] ROS 2 ${DISTRO} not found" >&2; exit 1; }

DEFAULT_PKGS="nav_interfaces atomic_move map_planner mission_manager sliding_map neupan_ros ons2_bringup pointcloud_saver"
[[ -d "${REPO_ROOT}/ros2_ws/src/level_frame" ]] && DEFAULT_PKGS+=" level_frame"
[[ -d "${REPO_ROOT}/ros2_ws/src/g1_sonic_nav_bridge" ]] && DEFAULT_PKGS+=" g1_sonic_nav_bridge"
PKGS="${ONS2_ROS2_PACKAGES:-${DEFAULT_PKGS}}"

set +u
source "/opt/ros/${DISTRO}/setup.bash"
set -u
cd "${REPO_ROOT}/ros2_ws"
echo "[ons2_build_ros2] ${DISTRO}: ${PKGS}"
MAKEFLAGS="${MAKEFLAGS:--j2}" colcon build --symlink-install --parallel-workers 2 \
  --packages-select ${PKGS} --cmake-args -DCMAKE_BUILD_TYPE=Release
