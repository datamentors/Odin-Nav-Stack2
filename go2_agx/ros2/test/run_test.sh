#!/bin/bash
# Build and run the go2_agx_ros2 test image for one or more ROS 2 distributions.
#   go2_agx/ros2/test/run_test.sh            # jazzy and humble
#   go2_agx/ros2/test/run_test.sh jazzy
# Output (logs + rosbridge_shapes.json) in go2_agx/ros2/test/out/<distro>/ (git-ignored).
set -u
ROOT=$(cd "$(dirname "$0")/../../.." && pwd)
DISTROS=${*:-jazzy humble}
rc=0
for d in $DISTROS; do
  echo "################ $d"
  docker build -q -f "$ROOT/go2_agx/ros2/test/Dockerfile" --build-arg ROS_DISTRO=$d -t go2-agx-ros2-test:$d "$ROOT" \
    || { echo "BUILD FAILED ($d)"; rc=1; continue; }
  out="$ROOT/go2_agx/ros2/test/out/$d"; rm -rf "$out"; mkdir -p "$out"
  docker run --rm --network none -v "$out:/out" go2-agx-ros2-test:$d || rc=1
done
exit $rc
