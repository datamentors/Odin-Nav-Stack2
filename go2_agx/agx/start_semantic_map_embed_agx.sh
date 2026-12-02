#!/bin/bash
# AGX ORIN. Dense (embedding) semantic map (RayFronts, ~/odin_test/docs/SEMANTIC_MAP_EMBED.md): the camera views fused
# into voxels on the GPU, queried by text in the cells of /map. Two processes, as the detector (same containers, venv):
#   embedsvc  services/semantic_map_embed_service.py in the container odin-gpu, 127.0.0.1:$EMBED_PORT
#   embed     nodes/semantic_map_embed_node.py in the container odin-agx (ROS node /semantic_map_embed:
#             /map/semantic/embed/*)
# Started by the autostart when SEMANTIC_MAP (network.env) is embedding or object+embedding. Each run saves to
# ~/odin_test/semantic_maps/<date>/ ("save" on /map/semantic/embed/command, and at shutdown; written by the service).
# Needs start_odin_agx.sh and start_depth_agx.sh first, and map_server's /map (ONS2).
# Stop: ~/odin_test/stop_semantic_map_embed_agx.sh
D=$HOME/odin_test; mkdir -p $D/logs $D/semantic_maps; . $D/agx_lib.sh
agx_alive driver || { echo "First run: ~/odin_test/start_odin_agx.sh go2"; exit 1; }
agx_alive depth || { echo "First run: ~/odin_test/start_depth_agx.sh (the lidar depth image)"; exit 1; }

gpu_start_service embedsvc $EMBED_PORT services.semantic_map_embed_service $D/RayFronts || exit 1
agx_start_node embed semantic_map_embed_node.py "_save_dir:=$D/semantic_maps" || exit 1
echo "OK: embedding semantic map running (process embed in $AGX_CTR). Query: rostopic pub -1 /map/semantic/embed/query std_msgs/String suitcase"
