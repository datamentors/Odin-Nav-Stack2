#!/bin/bash
# Build and run the ROS 2 test images for one or more distributions.
#   go2_agx/ros2/test/run_test.sh            # jazzy and humble
#   go2_agx/ros2/test/run_test.sh jazzy
# Per distribution: stage "test" (nodes, fake-SDK leg bridge, safety gate; any host), then stage "sdk" (the real
# Unitree SDK2 smoke test, no robot, no network; only on an arm64 host: the SDK libraries are aarch64).
# Output (logs + rosbridge_shapes.json) in go2_agx/ros2/test/out/<distro>/ (git-ignored).
set -u
ROOT=$(cd "$(dirname "$0")/../../.." && pwd)
DISTROS=${*:-jazzy humble}
rc=0
for d in $DISTROS; do
  echo "################ $d"
  docker build -q -f "$ROOT/go2_agx/ros2/test/Dockerfile" --target test --build-arg ROS_DISTRO=$d -t go2-agx-ros2-test:$d "$ROOT" \
    || { echo "BUILD FAILED ($d)"; rc=1; continue; }
  out="$ROOT/go2_agx/ros2/test/out/$d"; rm -rf "$out"; mkdir -p "$out"
  docker run --rm --network none -v "$out:/out" go2-agx-ros2-test:$d || rc=1
  if [ "$(uname -m)" = aarch64 ]; then
    echo "################ $d, real Unitree SDK2 (no robot)"
    docker build -q -f "$ROOT/go2_agx/ros2/test/Dockerfile" --target sdk --build-arg ROS_DISTRO=$d -t go2-leg-bridge-sdk:$d "$ROOT" \
      || { echo "BUILD FAILED (sdk, $d)"; rc=1; continue; }
    docker run --rm --network none go2-leg-bridge-sdk:$d || rc=1
  else
    echo "== real-SDK smoke test skipped: $(uname -m) host (needs arm64)"
  fi
done
exit $rc
