#!/bin/bash
# AGX ORIN. GPU object detector for ONS2: a selectable light detector + tracker (+ embedder, captioner). Guide (models,
# topics): ~/odin_test/docs/DETECTOR.md. Two processes, the pattern of every GPU feature here:
#   yolosvc    services/detector_service.py in the container odin-gpu, 127.0.0.1:$DET_PORT
#   yolo     nodes/detector_node.py in the container odin-agx (ROS node /yolo_detector)
# Selection: DETECTOR, TRACKER and CAPTIONER in ~/.config/go2_agx/detector.env (template go2_agx/detector.env.example);
# the options override it for this start only (the watchdog and autostart start without options).
# Needs start_odin_agx.sh and start_depth_agx.sh first; Go2: ons2_start.sh --with-yolo-agx.
# Stop: ~/odin_test/stop_yolo_gpu_agx.sh
D=$HOME/odin_test; mkdir -p $D/logs; . $D/agx_lib.sh
[ -f ~/.config/go2_agx/detector.env ] && . ~/.config/go2_agx/detector.env
while [ $# -gt 0 ]; do
  case $1 in
    --detector) DETECTOR=$2; shift 2 ;;
    --tracker)  TRACKER=$2; shift 2 ;;
    --captioner) CAPTIONER=$2; shift 2 ;;
    *) echo "usage: $0 [--detector yolov5|rfdetr|yoloe|none] [--tracker none|iou|botsort|botsort_reid|sam2] [--captioner none|florence]"; exit 1 ;;
  esac
done
DETECTOR=${DETECTOR:-yolov5}; TRACKER=${TRACKER:-none}; CAPTIONER=${CAPTIONER:-none}
agx_alive driver || { echo "First run: ~/odin_test/start_odin_agx.sh go2"; exit 1; }
agx_alive depth || echo "WARNING: no depth (start_depth_agx.sh): detections will have no 3D position"

echo "Detector $DETECTOR, tracker $TRACKER, captioner $CAPTIONER"
gpu_start_service yolosvc $DET_PORT "services.detector_service $DETECTOR $TRACKER $CAPTIONER" || exit 1
agx_start_node yolo detector_node.py "__name:=yolo_detector" || exit 1
echo "OK: detector running on the AGX GPU (process yolo in $AGX_CTR). Go2: ons2_start.sh --with-yolo-agx"
