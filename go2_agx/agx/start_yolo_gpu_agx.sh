#!/bin/bash
# AGX ORIN. GPU object detector for ONS2: a selectable light detector + tracker. Guide (models, topics):
# ~/odin_test/detector/README.md. Two processes:
#   yolosvc  detector/detector_service.py in the container odin-gpu, 127.0.0.1:8750
#   yolo     detector/detector_node.py in the container odin-agx (ROS node /yolo_detector)
# Selection: DETECTOR, TRACKER and CAPTIONER in ~/.config/go2_agx/detector.env (template go2_agx/detector.env.example);
# SEMANTIC_MAP in ~/.config/go2_agx/network.env: with "embedding" or "object+embedding" the dense semantic map is
# (re)started with the detector (start_dense_map_agx.sh), otherwise it is stopped. The options override them for this
# start only (the watchdog and autostart start without options).
# Needs start_odin_agx.sh and start_depth_agx.sh first; Go2: ons2_start.sh --with-yolo-agx.
# Stop: ~/odin_test/stop_yolo_gpu_agx.sh
D=$HOME/odin_test; DET=$D/detector; mkdir -p $D/logs; . $D/agx_lib.sh
[ -f ~/.config/go2_agx/detector.env ] && . ~/.config/go2_agx/detector.env
CONF="${GO2_AGX_CONF:-$HOME/.config/go2_agx/network.env}"; [ -f "$CONF" ] && . "$CONF"   # SEMANTIC_MAP
while [ $# -gt 0 ]; do
  case $1 in
    --detector) DETECTOR=$2; shift 2 ;;
    --tracker)  TRACKER=$2; shift 2 ;;
    --captioner) CAPTIONER=$2; shift 2 ;;
    --semantic-map) SEMANTIC_MAP=$2; shift 2 ;;
    *) echo "usage: $0 [--detector yolov5|rfdetr|yoloe|none] [--tracker none|iou|botsort|botsort_reid|sam2] [--captioner none|florence] [--semantic-map object+embedding|object|embedding|none]"; exit 1 ;;
  esac
done
DETECTOR=${DETECTOR:-yolov5}; TRACKER=${TRACKER:-none}; CAPTIONER=${CAPTIONER:-none}; SEMANTIC_MAP=${SEMANTIC_MAP:-none}
semantic_map_valid "$SEMANTIC_MAP" || { echo "SEMANTIC_MAP=$SEMANTIC_MAP: use object+embedding, object, embedding or none"; exit 1; }
agx_alive driver || { echo "First run: ~/odin_test/start_odin_agx.sh go2"; exit 1; }
agx_alive depth || echo "WARNING: no depth (start_depth_agx.sh): detections will have no 3D position"

# 1. GPU service (restarted so a new model/code/selection is always picked up)
SVC_LOG=$(gpu_log yolosvc)
gpu_ensure || { echo "Container $GPU_CTR failed to start"; exit 1; }
echo "Detector $DETECTOR, tracker $TRACKER, captioner $CAPTIONER"
gpu_start yolosvc "cd $DET && exec $(gpu_perc)/.venv/bin/python $DET/detector_service.py $DETECTOR $TRACKER $CAPTIONER" \
  || { echo "GPU service failed: tail $SVC_LOG"; exit 1; }
ok=0; for i in $(seq 1 120); do sleep 1; curl -sf -m 2 http://127.0.0.1:$DET_PORT/health >/dev/null && { ok=1; break; }; gpu_alive yolosvc || break; done
[ $ok = 1 ] || { echo "GPU service failed: tail $SVC_LOG"; tail -8 $SVC_LOG; exit 1; }
echo "OK: $(grep -m1 "Detector service" $SVC_LOG)  [container $GPU_CTR]"

# 2. ROS node, with the ROS-free logic next to it (topics, frames and thresholds: the node's defaults)
agx_cp $DET/detector_node.py /detector_node.py && agx_cp $D/perception_core/. /perception_core
agx_start yolo "python3 /detector_node.py __name:=yolo_detector"
for i in $(seq 1 30); do sleep 1; grep -q "initialized with" $(agx_log yolo) 2>/dev/null && break; done
if grep -q "initialized with" $(agx_log yolo) 2>/dev/null; then
  echo "OK: detector running on the AGX GPU (process yolo in $AGX_CTR). Go2: ons2_start.sh --with-yolo-agx"
else
  echo "Detector node not ready: tail $(agx_log yolo)"; tail -8 $(agx_log yolo) 2>&1; exit 1
fi

# 3. Dense semantic map (SEMANTIC_MAP with embedding): restarted with the detector, as its own two processes
if semantic_map_has "$SEMANTIC_MAP" embedding; then $D/start_dense_map_agx.sh; else $D/stop_dense_map_agx.sh >/dev/null; fi
