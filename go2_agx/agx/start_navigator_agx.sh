#!/bin/bash
# AGX ORIN. Starts an external navigator of the Go2 navigator contract (dm-voice_robot_demo docs/GO2_CONTRACT.md 3c):
# a node that takes /navigator/command {op: goto|stop, mission_id, instruction, target}, publishes /navigator/status
# {provider, mission_id, state: NAVIGATING|ARRIVED|FAILED|STOPPED, message} and drives ONLY through NeuPAN
# (/waypoint_manager/dynamic_goal), so the safety gate and stop work as with ONS2. The supervisor calls it after ONS2.
#   ~/odin_test/start_navigator_agx.sh <name>        e.g.  alpamayo
#   stop: ~/odin_test/stop_navigator_agx.sh
# One block per navigator. The node itself comes from its own work item; this script only finds and starts it:
#   $D/navigators/<name>/start.sh   (must start its GPU service if any, then the ROS 1 node as process "navigator")
D=$HOME/odin_test; . $D/agx_lib.sh
NAME=${1:?usage: $0 <name>}
agx_running || { echo "ERROR: container $AGX_CTR is not running (start_odin_agx.sh go2 first)"; exit 1; }
S=$D/navigators/$NAME/start.sh
[ -x "$S" ] || { echo "ERROR: navigator $NAME is not installed on this robot ($S)"; exit 1; }
"$S" || { echo "ERROR: $S failed: tail $(agx_log navigator)"; exit 1; }
for i in $(seq 1 10); do sleep 1; agx_alive navigator && { echo "OK: navigator $NAME running"; exit 0; }; done
echo "ERROR: navigator $NAME did not stay up: tail $(agx_log navigator)"; exit 1
