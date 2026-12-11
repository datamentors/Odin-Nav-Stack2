#!/bin/bash
# AGX ORIN. Stops whichever external localiser runs (the relay process "localiser" in odin-agx and its GPU service).
# The Odin1 driver keeps running; TF map -> odom disappears with the relay.
D=$HOME/odin_test; . $D/agx_lib.sh
agx_stop_proc localiser
gpu_stop_proc merloc
pkill -u $(id -u) -f "[m]erloc_service.py" 2>/dev/null
echo "Stopped."
