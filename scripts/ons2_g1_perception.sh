#!/usr/bin/env bash
# GPU model services for the G1, in their own container (odin-gpu-g1: image odin-gpu:go2, nvidia runtime, host network):
# YOLOv5l on 127.0.0.1:8750 and Florence-2 on 127.0.0.1:8740 (the same ROS-free services as the Go2's, go2_agx/agx/).
#   scripts/ons2_g1_perception.sh setup | build-engine [--force] | start [--no-florence] | stop | status | logs [yolo|florence] [N]
# The ROS side (detector, tracks, semantic map) runs in the nav container: scripts/ons2_g1.sh start --perception.
#   setup   builds nothing: stages ONS2_PERCEPTION_DIR (default ~/.cache/ons2_g1/perception): yolo_gpu/ (service + the yolov5 code from the
#           submodule), models/yolov5l.pt (official v7.0 weights, checked), calib.yaml (this Odin's, from the driver container),
#           odin-perception/ (code only, copied out of the image: the nav container runs the camera frame server from it).
#   build-engine  builds the YOLOv5l TensorRT FP16 engine ONCE, in a docker run of odin-gpu:go2 (~15 min of GPU, stops the model container first),
#           into ONS2_PERCEPTION_DIR/trt (a host folder: it survives container and stack restarts). `start` then uses it (about 7x faster:
#           22 ms vs 155 ms per image on the Orin NX) and falls back to the PyTorch service if it is missing or was built by another
#           TensorRT version (rebuild after a JetPack/image update). The Orin's GPU shares the RAM: the build needs ~2-3 GB free
#           (ONS2_TRT_WORKSPACE_MB, default 1024; stop other heavy services if it fails with 'insufficient memory').
#   start   container up, services started inside it, waits for their /health. Image: docker build -f go2_agx/agx/docker/Dockerfile.gpu -t odin-gpu:go2 .
# The services never touch the robot's actuators. They are heavy: the GPU and ~3 GB of RAM are shared with everything else.
set -u
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
NAME=odin-gpu-g1
IMAGE="${ODIN_GPU_IMAGE:-odin-gpu:go2}"
PDIR="${ONS2_PERCEPTION_DIR:-${HOME}/.cache/ons2_g1/perception}"
PERC=/opt/odin-perception
TRT="${PDIR}/trt"
CTR_ARGS=(--runtime nvidia --network host --ipc host -e HOME=/perception/home -e PYTHONUNBUFFERED=1 -v "${PDIR}":/perception -v "${REPO_ROOT}/go2_agx/agx":/agx:ro)
trt_version() { docker run --rm "${CTR_ARGS[@]}" "${IMAGE}" python3 -c "import sys; sys.path.append('/usr/lib/python3.10/dist-packages'); import tensorrt; print(tensorrt.__version__)" 2>/dev/null; }
running() { [ "$(docker inspect -f '{{.State.Running}}' "${NAME}" 2>/dev/null)" = true ]; }
fail() { echo "[ons2_g1_perception][FAIL] $*" >&2; exit 1; }
have_image() { docker image inspect "${IMAGE}" >/dev/null 2>&1 || fail "no image ${IMAGE} (docker build -f go2_agx/agx/docker/Dockerfile.gpu -t ${IMAGE} .)"; }

case "${1:-status}" in
  setup)
    have_image
    [ -f "${REPO_ROOT}/yolov5/hubconf.py" ] || fail "yolov5 submodule is empty: git submodule update --init yolov5"
    mkdir -p "${PDIR}"/{yolo_gpu,models,home,logs,odin-perception,trt}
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
  build-engine)
    have_image
    [ -f "${PDIR}/models/yolov5l.pt" ] || fail "not staged: scripts/ons2_g1_perception.sh setup"
    if [ -f "${TRT}/yolov5l_fp16.engine" ] && [ "${2:-}" != --force ]; then echo "[ons2_g1_perception] engine exists (${TRT}/yolov5l_fp16.engine); --force rebuilds"; exit 0; fi
    running && { echo "[ons2_g1_perception] stopping the model container (the build needs the GPU memory)"; docker stop "${NAME}" >/dev/null; docker rm "${NAME}" >/dev/null; }
    mkdir -p "${TRT}"
    ENV_ARGS=(-e YOLO_GPU_DIR=/perception/yolo_gpu -e YOLO_TRT_DIR=/perception/trt -e YOLO_WEIGHTS=/perception/models/yolov5l.pt -e PIP_NO_INDEX=1)
    if [ -f "${TRT}/yolov5l.onnx" ] && [ -f "${TRT}/names.json" ] && [ "${2:-}" != --force ]; then echo "== 1/2 ONNX exists"; else
      echo "== 1/2 .pt -> ONNX"
      docker run --rm "${CTR_ARGS[@]}" "${ENV_ARGS[@]}" "${IMAGE}" ${PERC}/.venv/bin/python /agx/yolo_trt/export_onnx.py || fail "ONNX export"
    fi
    echo "== 2/2 trtexec (about 15 minutes; log ${PDIR}/logs/trtexec.log)"
    docker run --rm "${CTR_ARGS[@]}" "${IMAGE}" bash -c "cd /perception/trt && /usr/src/tensorrt/bin/trtexec --onnx=yolov5l.onnx --saveEngine=yolov5l_fp16.engine.new --fp16 \
      --minShapes=images:1x3x256x256 --optShapes=images:1x3x544x640 --maxShapes=images:1x3x640x640 --memPoolSize=workspace:${ONS2_TRT_WORKSPACE_MB:-1024}" > "${PDIR}/logs/trtexec.log" 2>&1 \
      || { tail -n 6 "${PDIR}/logs/trtexec.log"; fail "trtexec failed"; }
    mv "${TRT}/yolov5l_fp16.engine.new" "${TRT}/yolov5l_fp16.engine"
    { trt_version; sha256sum "${PDIR}/models/yolov5l.pt" | cut -d' ' -f1; } > "${TRT}/engine.meta"
    echo "[ons2_g1_perception] engine ready: ${TRT}/yolov5l_fp16.engine ($(du -h "${TRT}/yolov5l_fp16.engine" | cut -f1), TensorRT $(head -n1 "${TRT}/engine.meta"))"
    ;;
  start)
    have_image
    FLO=1; [ "${2:-}" = --no-florence ] && FLO=0
    [ -f "${PDIR}/models/yolov5l.pt" ] || fail "not staged: scripts/ons2_g1_perception.sh setup"
    running && { echo "[ons2_g1_perception] already running"; exit 0; }
    docker rm -f "${NAME}" >/dev/null 2>&1
    docker run -d --init --name "${NAME}" --stop-signal SIGINT "${CTR_ARGS[@]}" "${IMAGE}" sleep infinity >/dev/null || fail "docker run"
    mkdir -p "${PDIR}/home/perception_test"
    # YOLO: the TensorRT engine when it was built here by this TensorRT version (build-engine), else the PyTorch service.
    start_yolo() {  # $1 = trt|pytorch
      docker exec "${NAME}" bash -c 'pkill -f "yolo_(gpu|trt)_service[.]py"' >/dev/null 2>&1; sleep 1
      if [ "$1" = trt ]; then CMD="cd /agx/yolo_trt && exec ${PERC}/.venv/bin/python yolo_trt_service.py"; else CMD="cd /perception/yolo_gpu && exec ${PERC}/.venv/bin/python yolo_gpu_service.py"; fi
      docker exec -d "${NAME}" bash -c "exec env YOLO_GPU_PORT=8750 YOLO_GPU_DIR=/perception/yolo_gpu YOLO_TRT_DIR=/perception/trt YOLO_WEIGHTS=/perception/models/yolov5l.pt PIP_NO_INDEX=1 bash -c '${CMD}' > /perception/logs/yolo.log 2>&1"
      for _ in $(seq 1 90); do sleep 1; curl -sf -m 2 http://127.0.0.1:8750/health >/dev/null && return 0; done
      return 1
    }
    BACKEND=pytorch
    if [ -f "${TRT}/yolov5l_fp16.engine" ] && [ -f "${TRT}/names.json" ] && [ "${ONS2_YOLO_BACKEND:-tensorrt}" = tensorrt ]; then
      have="$(docker exec "${NAME}" python3 -c "import sys; sys.path.append('/usr/lib/python3.10/dist-packages'); import tensorrt; print(tensorrt.__version__)" 2>/dev/null)"
      if [ "${have}" = "$(head -n1 "${TRT}/engine.meta" 2>/dev/null)" ]; then BACKEND=trt
      else echo "[ons2_g1_perception] engine built with TensorRT '$(head -n1 "${TRT}/engine.meta" 2>/dev/null)', here ${have}: using PyTorch (rebuild: build-engine --force)"; fi
    else echo "[ons2_g1_perception] no TensorRT engine (build-engine): using the PyTorch YOLO"; fi
    ok=0; start_yolo "${BACKEND}" && ok=1
    if [ "${ok}" != 1 ] && [ "${BACKEND}" = trt ]; then
      tail -n 4 "${PDIR}/logs/yolo.log" 2>/dev/null; echo "[ons2_g1_perception] TensorRT service did not start: falling back to PyTorch"
      start_yolo pytorch && ok=1
    fi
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
  *) echo "usage: $0 setup | build-engine [--force] | start [--no-florence] | stop | status | logs [yolo|florence] [N]" >&2; exit 2 ;;
esac
