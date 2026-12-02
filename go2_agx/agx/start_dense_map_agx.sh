#!/bin/bash
# AGX ORIN. Dense semantic map (RayFronts, ~/odin_test/detector/DENSE_MAP.md): the camera views fused into voxels on
# the GPU, queried by text in the cells of /map. Two processes, as the GPU detector (same containers, same venv):
#   densesvc  detector/dense_map_service.py in the container odin-gpu, 127.0.0.1:8760 (RayFronts: ~/odin_test/RayFronts)
#   densemap  detector/dense_map_node.py in the container odin-agx (ROS node /dense_map: /map/semantic/*)
# Saved maps ("save" on /map/semantic/command): ~/odin_test/dense_maps/<date>/ (written by the service in odin-gpu).
# Needs start_odin_agx.sh and start_depth_agx.sh first, and map_server's /map (ONS2).
# Stop: ~/odin_test/stop_dense_map_agx.sh
D=$HOME/odin_test; DET=$D/detector; mkdir -p $D/logs $D/dense_maps; . $D/agx_lib.sh
agx_alive driver || { echo "First run: ~/odin_test/start_odin_agx.sh go2"; exit 1; }
agx_alive depth || { echo "First run: ~/odin_test/start_depth_agx.sh (the lidar depth image)"; exit 1; }

# 1. GPU service (restarted so new code is always picked up; the RADIO weights come from torch hub on the first start)
SVC_LOG=$(gpu_log densesvc)
gpu_ensure || { echo "Container $GPU_CTR failed to start"; exit 1; }
gpu_start densesvc "cd $DET && PYTHONPATH=$D:$D/RayFronts exec $(gpu_perc)/.venv/bin/python $DET/dense_map_service.py" \
  || { echo "Dense map service failed: tail $SVC_LOG"; exit 1; }
ok=0; for i in $(seq 1 60); do sleep 1; curl -sf -m 2 http://127.0.0.1:8760/health >/dev/null && { ok=1; break; }; gpu_alive densesvc || break; done
[ $ok = 1 ] || { echo "Dense map service failed: tail $SVC_LOG"; tail -8 $SVC_LOG; exit 1; }
echo "OK: $(grep -m1 "Dense map service" $SVC_LOG)  [container $GPU_CTR]"

# 2. ROS node, with the ROS-free geometry next to it
agx_cp $DET/dense_map_node.py /dense_map_node.py && agx_cp $D/perception_core/. /perception_core
agx_start densemap "python3 /dense_map_node.py _save_dir:=$D/dense_maps"
for i in $(seq 1 30); do sleep 1; grep -q "initialized with" $(agx_log densemap) 2>/dev/null && break; done
if grep -q "initialized with" $(agx_log densemap) 2>/dev/null; then
  echo "OK: dense map running (process densemap in $AGX_CTR). Query: rostopic pub -1 /map/semantic/query std_msgs/String suitcase"
else
  echo "Dense map node not ready: tail $(agx_log densemap)"; tail -8 $(agx_log densemap) 2>&1; exit 1
fi
