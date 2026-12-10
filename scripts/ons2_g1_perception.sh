#!/usr/bin/env bash
# GPU model services for the G1, in their own container (odin-gpu-g1: image odin-gpu:go2, nvidia runtime, host network):
# YOLOv5l on 127.0.0.1:8750 and Florence-2 on 127.0.0.1:8740 (the same ROS-free services as the Go2's, go2_agx/agx/).
#   scripts/ons2_g1_perception.sh setup | start [--no-florence] | stop | status | logs [yolo|florence] [N]
# The ROS side (detector, tracks, semantic map) runs in the nav container: scripts/ons2_g1.sh start --perception.
#   setup   builds nothing: stages ONS2_PERCEPTION_DIR (default ~/.cache/ons2_g1/perception): yolo_gpu/ (service + the yolov5 code from the
#           submodule), models/yolov5l.pt (official v7.0 weights, checked), calib.yaml (this Odin's, from the driver container),
#           odin-perception/ (code only, copied out of the image: the nav container runs the camera frame server from it).
#   start   container up, services started inside it, waits for their /health. Image: docker build -f go2_agx/agx/docker/Dockerfile.gpu -t odin-gpu:go2 .
# The services never touch the robot's actuators. They are heavy: the GPU and ~3 GB of RAM are shared with everything else.
set -u
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
NAME=odin-gpu-g1
IMAGE="${ODIN_GPU_IMAGE:-odin-gpu:go2}"
PDIR="${ONS2_PERCEPTION_DIR:-${HOME}/.cache/ons2_g1/perception}"
PERC=/opt/odin-perception
running() { [ "$(docker inspect -f '{{.State.Running}}' "${NAME}" 2>/dev/null)" = true ]; }
fail() { echo "[ons2_g1_perception][FAIL] $*" >&2; exit 1; }
have_image() { docker image inspect "${IMAGE}" >/dev/null 2>&1 || fail "no image ${IMAGE} (docker build -f go2_agx/agx/docker/Dockerfile.gpu -t ${IMAGE} .)"; }

case "${1:-status}" in
  setup)
    have_image
    [ -f "${REPO_ROOT}/yolov5/hubconf.py" ] || fail "yolov5 submodule is empty: git submodule update --init yolov5"
    mkdir -p "${PDIR}"/{yolo_gpu,models,home,logs,odin-perception}
    rsync -a "${REPO_ROOT}/go2_agx/agx/yolo_gpu/" "${PDIR}/yolo_gpu/" || fail "rsync yolo_gpu"
    rsync -a --exclude .git "${REPO_ROOT}/yolov5/" "${PDIR}/yolo_gpu/yolov5/" || fail "rsync yolov5"
    bash "${REPO_ROOT}/go2_agx/agx/yolo_trt/get_weights.sh" --one yolov5l "${PDIR}/models/yolov5l.pt" || fail "weights"
    if docker inspect odin-ros2-g1 >/dev/null 2>&1; then
      docker cp odin-ros2-g1:/root/.ros/odin_ros_driver/calib.yaml "${PDIR}/calib.yaml" && echo "calib.yaml from the driver container" \
        || echo "WARNING: no calib.yaml from the driver (start it first): intrinsics fall back to defaults"
    else echo "WARNING: driver container not running: no calib.yaml (intrinsics fall back to defaults)"; fi
    docker run --rm "${IMAGE}" tar -C "${PERC}" --exclude=.venv --exclude=models --exclude=.git -cf - . | tar -x -C "${PDIR}/odin-perception" \
      || fail "copy odin-perception"
    echo "[ons2_g1_perception] staged in ${PDIR}"
    ;;
  start)
    have_image
    FLO=1; [ "${2:-}" = --no-florence ] && FLO=0
    [ -f "${PDIR}/models/yolov5l.pt" ] || fail "not staged: scripts/ons2_g1_perception.sh setup"
    running && { echo "[ons2_g1_perception] already running"; exit 0; }
    docker rm -f "${NAME}" >/dev/null 2>&1
    docker run -d --init --name "${NAME}" --runtime nvidia --network host --ipc host --stop-signal SIGINT \
      -e HOME=/perception/home -e PYTHONUNBUFFERED=1 -v "${PDIR}":/perception -v "${REPO_ROOT}/go2_agx/agx":/agx:ro \
      "${IMAGE}" sleep infinity >/dev/null || fail "docker run"
    mkdir -p "${PDIR}/home/perception_test"
    docker exec -d "${NAME}" bash -c "cd /perception/yolo_gpu && exec env YOLO_GPU_PORT=8750 YOLO_WEIGHTS=/perception/models/yolov5l.pt PIP_NO_INDEX=1 ${PERC}/.venv/bin/python yolo_gpu_service.py > /perception/logs/yolo.log 2>&1"
    ok=0; for _ in $(seq 1 90); do sleep 1; curl -sf -m 2 http://127.0.0.1:8750/health >/dev/null && { ok=1; break; }; done
    [ "${ok}" = 1 ] || { tail -n 8 "${PDIR}/logs/yolo.log" 2>/dev/null; fail "YOLO service did not come up (${PDIR}/logs/yolo.log)"; }
    echo "[ons2_g1_perception] YOLO: $(curl -s -m 2 http://127.0.0.1:8750/health)"
    if [ "${FLO}" = 1 ]; then
      docker exec -d "${NAME}" bash -c "cd ${PERC} && exec ${PERC}/.venv/bin/python /agx/florence_service.py > /perception/logs/florence.log 2>&1"
      ok=0; for _ in $(seq 1 180); do sleep 1; grep -q "Florence-2 ready" "${PDIR}/logs/florence.log" 2>/dev/null && { ok=1; break; }; done
      [ "${ok}" = 1 ] || { tail -n 8 "${PDIR}/logs/florence.log" 2>/dev/null; fail "Florence-2 service did not come up (${PDIR}/logs/florence.log)"; }
      echo "[ons2_g1_perception] Florence-2 up"
    fi
    ;;
  stop) docker stop "${NAME}" >/dev/null 2>&1; docker rm "${NAME}" >/dev/null 2>&1; echo "[ons2_g1_perception] stopped" ;;
  status)
    running || { echo "stopped"; exit 1; }
    echo "yolo: $(curl -s -m 2 http://127.0.0.1:8750/health || echo down)"
    echo "florence: $(grep -q "Florence-2 ready" "${PDIR}/logs/florence.log" 2>/dev/null && echo up || echo down)"
    ;;
  logs) tail -n "${3:-40}" "${PDIR}/logs/${2:-yolo}.log" ;;
  *) echo "usage: $0 setup|start [--no-florence]|stop|status|logs [yolo|florence] [N]" >&2; exit 2 ;;
esac
