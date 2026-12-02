#!/bin/bash
# AGX ORIN. Stops the dense semantic map (process densemap in the container odin-agx + the service densesvc in the
# container odin-gpu). The map in memory is lost: "save" on /map/semantic/command first to keep it.
D=$HOME/odin_test; . $D/agx_lib.sh
agx_stop_proc densemap
gpu_stop_proc densesvc
echo "Stopped."
