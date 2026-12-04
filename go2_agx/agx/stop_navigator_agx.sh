#!/bin/bash
# AGX ORIN. Stops whichever external navigator runs: its own stop.sh when it has one (GPU service), then the ROS node.
D=$HOME/odin_test; . $D/agx_lib.sh
for s in $D/navigators/*/stop.sh; do [ -x "$s" ] && "$s"; done
agx_stop_proc navigator
echo "Stopped."
