#!/bin/bash
# AGX ORIN. Stops the GPU detector (process yolo in the container odin-agx + the detector service in the container
# odin-gpu). The container odin-gpu keeps running (stop_odin_agx.sh all removes it).
D=$HOME/odin_test; . $D/agx_lib.sh
agx_stop_proc yolo
gpu_stop_proc yolosvc
echo "Stopped. (Back to the Go2 CPU YOLO: on the Go2 start ONS2 with --with-yolo instead of --with-yolo-agx)"
