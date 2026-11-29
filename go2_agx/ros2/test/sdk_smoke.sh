#!/bin/bash
# Inside go2-leg-bridge-sdk: the real-SDK node links, loads the SDK's CycloneDDS, starts and stops cleanly.
# No robot and no network (--network none): SDK2 DDS runs on lo; enable_motion is false, so the node makes
# no StandUp/Move/StandDown call at all. Nothing here can move hardware.
set +u
source /opt/ros/${ROS_DISTRO}/setup.bash
source /ws/install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} RCUTILS_COLORIZED_OUTPUT=0
BIN=/ws/install/go2_leg_bridge/lib/go2_leg_bridge/go2_leg_bridge_node
echo "== ROS_DISTRO=$ROS_DISTRO $(uname -m), RMW=${RMW_IMPLEMENTATION:-default (rmw_fastrtps_cpp)}, $(gcc --version | head -1)"
echo "== RPATH:"; readelf -d $BIN | grep -E "RPATH|RUNPATH"
echo "== DDS libraries loaded (ldd):"; ldd $BIN | grep -E "ddsc|fastrtps|rclcpp\.so"
echo "== /opt/ros/$ROS_DISTRO/lib has its own libddsc: $(ls /opt/ros/$ROS_DISTRO/lib/libddsc.so* /opt/ros/$ROS_DISTRO/lib/*-linux-gnu/libddsc.so.0.* 2>/dev/null | head -1); LD_LIBRARY_PATH has it: $(echo $LD_LIBRARY_PATH | tr : "\n" | grep -c linux-gnu)"
rc=0
ldd $BIN | grep -q "/opt/unitree_robotics/lib/libddsc.so" || { echo "FAIL: not the SDK's libddsc"; rc=1; }
echo "== run the real node 6 s: enable_motion=false, network_interface=lo, then SIGINT"
timeout --preserve-status -s INT 6 $BIN --ros-args -p enable_motion:=false -p network_interface:=lo > /tmp/node.log 2>&1
code=$?
cat /tmp/node.log | cut -c1-200
grep -q "vel_to_sdk ready (enable_motion=false" /tmp/node.log || { echo "FAIL: node did not come up"; rc=1; }
grep -q "motion was not enabled, nothing to stop" /tmp/node.log || { echo "FAIL: no clean shutdown"; rc=1; }
echo "== node exit code $code (0 = clean stop after SIGINT)"
[ $code -eq 0 ] || rc=1
echo "== informational: same node with RMW_IMPLEMENTATION=rmw_cyclonedds_cpp (ROS and SDK2 then share one libddsc)"
RMW_IMPLEMENTATION=rmw_cyclonedds_cpp timeout --preserve-status -s INT 6 $BIN --ros-args -p enable_motion:=false \
  -p network_interface:=lo > /tmp/node_cyc.log 2>&1
echo "   exit code $? ; ready: $(grep -c 'vel_to_sdk ready' /tmp/node_cyc.log); last lines:"
tail -n 3 /tmp/node_cyc.log | cut -c1-200
echo "== RESULT sdk_smoke=$rc"
exit $rc
