#!/bin/bash
# Runs inside the test image: unit tests, then the nodes with stubs, checked through rosbridge.
set +u
source /opt/ros/${ROS_DISTRO}/setup.bash
source /ws/install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} RCUTILS_COLORIZED_OUTPUT=0 PYTHONUNBUFFERED=1
OUT=${OUT:-/out}; LOG=$OUT/logs; mkdir -p $LOG
echo "== ROS_DISTRO=$ROS_DISTRO, $(python3 --version), vision_msgs $(ros2 pkg xml vision_msgs -t version 2>/dev/null)"
echo "== vision_msgs/msg/Detection3D:"; ros2 interface show vision_msgs/msg/Detection3D | grep -v '^\s*#' | grep -v '^\s*$' | head -40
echo "== unit tests (pytest)"
cd /ws/src/go2_agx_ros2 && python3 -m pytest -q -p no:cacheprovider test/ 2>&1 | tail -n 5
UNIT=${PIPESTATUS[0]}
cd /ws
echo "== start stubs, rosbridge, frame server, perception nodes"
python3 /test/stubs/fake_yolo_service.py 8750 > $LOG/fake_yolo.log 2>&1 &
python3 /test/stubs/fake_florence_service.py 8740 > $LOG/fake_florence.log 2>&1 &
python3 /test/stubs/stub_nav.py > $LOG/stub_nav.log 2>&1 &
python3 /test/stubs/synth_sensors.py > $LOG/synth.log 2>&1 &
ros2 launch rosbridge_server rosbridge_websocket_launch.xml > $LOG/rosbridge.log 2>&1 &
ros2 launch go2_agx_ros2 go2_agx_perception.launch.py use_sim_time:=false camera_info_topic:=/odin1/camera_info \
  calib_file:=none frame_server:=true odin_perception_dir:=/opt/odin-perception log_dir:=$LOG map_name:=sim_test \
  > $LOG/perception.log 2>&1 &
sleep 8
echo "== nodes:"; ros2 node list 2>/dev/null | sort
echo "== end-to-end through rosbridge"
python3 /test/check_rosbridge.py $OUT
E2E=$?
echo "== black box (follow_blackbox.log, first lines)"; head -n 8 $LOG/follow_blackbox.log 2>/dev/null
if [ $E2E -ne 0 ] || [ $UNIT -ne 0 ]; then echo "== perception.log (tail)"; tail -n 60 $LOG/perception.log; fi
echo "== RESULT unit=$UNIT e2e=$E2E"
[ $UNIT -eq 0 ] && [ $E2E -eq 0 ]
