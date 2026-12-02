#!/bin/bash
# AGX ORIN. Stops the embedding semantic map (process embed in the container odin-agx + the service embedsvc in the
# container odin-gpu). The node saves the map first when it has a save folder.
D=$HOME/odin_test; . $D/agx_lib.sh
agx_stop_proc embed
gpu_stop_proc embedsvc
echo "Stopped."
