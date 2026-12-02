#!/usr/bin/env python3
"""Downloads and prepares every model of the perception stack, once, into the folders the services load them from.
Run it with the GPU services' Python (it uses torch, TensorRT and the detector's packages), the robot idle:

    AGX:    docker exec -e HOME=$HOME -e PYTHONPATH=$HOME/odin_test:$HOME/odin_test/RayFronts \
              odin-gpu bash -c '$(ls -d /opt/odin-perception ~/odin-perception 2>/dev/null | head -1)/.venv/bin/python ~/odin_test/setup_models.py'
    laptop: PYTHONPATH=go2_agx/agx:go2_agx/third_party/RayFronts <the detector venv>/bin/python go2_agx/agx/setup_models.py

Each model has its own function (download + prepare); main() runs them all: comment out the ones not needed. A file
already there is kept (delete it to fetch / build it again). TensorRT engines only load with the TensorRT that built
them: run the script again after a JetPack / image update (delete the .engine files first).

Model                     | Used by                                 | License (check before commercial use)
--------------------------|-----------------------------------------|----------------------------------------------------
YOLOv5l (COCO)            | DETECTOR=yolov5 (TensorRT engine)       | AGPL-3.0           https://github.com/ultralytics/yolov5
RF-DETR Large (COCO)      | DETECTOR=rfdetr (TensorRT engine)       | Apache-2.0         https://github.com/roboflow/rf-detr
YOLOE-11S-seg + MobileCLIP| DETECTOR=yoloe (open vocabulary)        | AGPL-3.0 (YOLOE)   https://github.com/ultralytics/ultralytics
  text encoder            |                                         | MobileCLIP: Apple's terms, https://github.com/apple/ml-mobileclip
OSNet x0.25 (MSMT17)      | TRACKER=botsort_reid (TensorRT engine)  | MIT                https://github.com/KaiyangZhou/deep-person-reid
SAM 2.1 Hiera tiny        | TRACKER=sam2                            | Apache-2.0         https://github.com/facebookresearch/sam2
OpenCLIP ViT-B/32 LAION-2B| object embeddings (semantic map)        | MIT                https://huggingface.co/laion/CLIP-ViT-B-32-laion2B-s34B-b79K
Florence-2 base-ft        | Florence-2 service, CAPTIONER=florence  | MIT                https://huggingface.co/microsoft/Florence-2-base-ft
RADIO v2.5-B + SigLIP     | SEMANTIC_MAP=embedding (dense map)      | RADIO: NVIDIA Source Code License-NC, NON-COMMERCIAL
  SO400M text tower       |                                         |   https://github.com/NVlabs/RADIO (C-RADIO models are the commercial ones)
                          |                                         | SigLIP: Apache-2.0 https://huggingface.co/timm/ViT-SO400M-14-SigLIP-384
"""
import hashlib
import os
import shutil
import subprocess
import sys
import tempfile
import urllib.request

from models.detectors import MODELS, WEIGHTS

HOME = os.path.expanduser("~")
AGX = os.path.dirname(os.path.abspath(__file__))           # ~/odin_test on the robot, go2_agx/agx in the repository
os.environ["HF_HUB_OFFLINE"] = "0"                         # this script downloads (models/dense_encoder.py defaults to offline)

YOLOV5_PT = os.path.join(HOME, "odin_test/yolo/ros_ws/src/yolo_ros/scripts/models/yolov5l.pt")   # yolo_trt/export_onnx.py
FLORENCE_DIR = os.path.join(os.environ.get("ODIN_PERCEPTION") or os.path.join(HOME, "odin-perception"),
                            "models/florence2-base-ft")                                         # florence_service.py
TRTEXEC = "/usr/src/tensorrt/bin/trtexec"


# ---------------------------------------------------------------- helpers

def download(url, dst, sha256=None):
    """url -> dst (kept when already there; a .part file until complete; checked against sha256 when given)."""
    if os.path.exists(dst):
        print("  have %s" % dst)
        return dst
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    print("  downloading %s" % url, flush=True)
    with urllib.request.urlopen(url, timeout=60) as r, open(dst + ".part", "wb") as f:   # a stalled read fails
        shutil.copyfileobj(r, f, 1 << 20)
    if sha256 and hashlib.sha256(open(dst + ".part", "rb").read()).hexdigest() != sha256:
        os.remove(dst + ".part")
        raise RuntimeError("%s: checksum mismatch" % url)
    os.replace(dst + ".part", dst)
    print("  -> %s (%.0f MB)" % (dst, os.path.getsize(dst) / 1e6))
    return dst


def hf_file(repo, filename, dst):
    """One file of a Hugging Face repository -> dst."""
    return download("https://huggingface.co/%s/resolve/main/%s" % (repo, filename), dst)


def build_engine(onnx, engine, shapes=None):
    """ONNX -> FP16 TensorRT engine (trtexec when there, as on the AGX; else TensorRT's Python API). shapes:
    (input name, min, opt, max) for a dynamic input, each as "1x3x256x128"."""
    if os.path.exists(engine):
        print("  have %s" % engine)
        return engine
    print("  building %s (minutes; the robot should be idle)" % engine, flush=True)
    if os.path.exists(TRTEXEC):
        cmd = [TRTEXEC, "--onnx=" + onnx, "--saveEngine=" + engine + ".part", "--fp16", "--memPoolSize=workspace:2048"]
        if shapes:
            n, lo, opt, hi = shapes
            cmd += ["--minShapes=%s:%s" % (n, lo), "--optShapes=%s:%s" % (n, opt), "--maxShapes=%s:%s" % (n, hi)]
        with open(engine + ".log", "w") as log:
            subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT, check=True)
    else:
        import tensorrt as trt
        logger = trt.Logger(trt.Logger.WARNING)
        b = trt.Builder(logger)
        net, cfg = b.create_network(0), b.create_builder_config()
        parser = trt.OnnxParser(net, logger)
        if not parser.parse(open(onnx, "rb").read()):
            raise RuntimeError([parser.get_error(i) for i in range(parser.num_errors)])
        cfg.set_flag(trt.BuilderFlag.FP16)
        cfg.set_memory_pool_limit(trt.MemoryPoolType.WORKSPACE, 2 << 30)
        if shapes:
            dims = lambda s: tuple(int(v) for v in s.split("x"))
            p = b.create_optimization_profile()
            p.set_shape(shapes[0], dims(shapes[1]), dims(shapes[2]), dims(shapes[3]))
            cfg.add_optimization_profile(p)
        data = b.build_serialized_network(net, cfg)
        if data is None:
            raise RuntimeError("TensorRT build failed: %s" % onnx)
        open(engine + ".part", "wb").write(data)
    os.replace(engine + ".part", engine)
    print("  -> %s" % engine)
    return engine


# ---------------------------------------------------------------- one function per model (download + prepare)

def yolov5():
    """YOLOv5l v7.0 weights -> ONNX (yolo_trt/export_onnx.py) -> FP16 engine with dynamic image size."""
    download("https://github.com/ultralytics/yolov5/releases/download/v7.0/yolov5l.pt", YOLOV5_PT,
             "2f603b7354c25454d1270663a14d8ddc1eea98e5eebc1d84ce0c6e3150fa155f")
    onnx = os.path.join(os.path.dirname(WEIGHTS["yolov5"]), "yolov5l.onnx")
    if not os.path.exists(WEIGHTS["yolov5"]) and not os.path.exists(onnx):
        subprocess.run([sys.executable, os.path.join(AGX, "yolo_trt/export_onnx.py")], check=True)
    build_engine(onnx, WEIGHTS["yolov5"], ("images", "1x3x256x256", "1x3x544x640", "1x3x640x640"))


def rfdetr():
    """RF-DETR Large -> ONNX (the rfdetr package, in a throwaway venv on the CPU: ~1-2 GB) -> FP16 engine."""
    onnx = os.path.join(MODELS, "rfdetr_large.onnx")
    if not os.path.exists(WEIGHTS["rfdetr"]) and not os.path.exists(onnx):
        with tempfile.TemporaryDirectory() as venv:
            subprocess.run([sys.executable, "-m", "venv", venv], check=True)
            py = os.path.join(venv, "bin/python")
            subprocess.run([py, "-m", "pip", "install", "-q", "rfdetr==1.12.1", "onnx==1.17.0", "onnxsim"], check=True)
            export = ("import rfdetr, shutil, tempfile\n"
                      "with tempfile.TemporaryDirectory() as d:\n"
                      "    shutil.move(str(rfdetr.RFDETRLarge().export(output_dir=d, verbose=False)), %r)" % onnx)
            subprocess.run([py, "-c", export], check=True, cwd=MODELS)
    build_engine(onnx, WEIGHTS["rfdetr"])


def yoloe():
    """YOLOE-11S-seg and the MobileCLIP text encoder Ultralytics loads from the same folder (detectors.py)."""
    base = "https://github.com/ultralytics/assets/releases/download/v8.4.0/"
    download(base + "yoloe-11s-seg.pt", WEIGHTS["yoloe"])
    download(base + "mobileclip_blt.ts", os.path.join(MODELS, "mobileclip_blt.ts"))


def osnet():
    """OSNet x0.25 Re-ID (BoxMOT downloads it) -> ONNX with a dynamic batch -> FP16 engine (trackers.py)."""
    import torch
    from boxmot.reid.core.runtime import ReID
    pt = os.path.join(MODELS, "osnet_x0_25_msmt17.pt")
    base = os.path.splitext(pt)[0]
    if not os.path.exists(base + "_fp16.engine") and not os.path.exists(base + ".onnx"):
        rt = ReID(pt, device="cuda", half=False)
        model = next(m for m in (getattr(rt.model, "model", None), rt.model) if isinstance(m, torch.nn.Module)).eval()
        with torch.no_grad():
            torch.onnx.export(model, torch.zeros(1, 3, 256, 128, device="cuda"), base + ".onnx", opset_version=17,
                              input_names=["images"], output_names=["output"],
                              dynamic_axes={"images": {0: "batch"}, "output": {0: "batch"}})
    build_engine(base + ".onnx", base + "_fp16.engine", ("images", "1x3x256x128", "4x3x256x128", "32x3x256x128"))


def sam2():
    """SAM 2.1 Hiera tiny checkpoint (trackers.py)."""
    download("https://dl.fbaipublicfiles.com/segment_anything_2/092824/sam2.1_hiera_tiny.pt",
             os.path.join(MODELS, "sam2.1_hiera_tiny.pt"))


def openclip():
    """OpenCLIP ViT-B/32 LAION-2B weights (embedder.py)."""
    from models.embedder import WEIGHTS as CLIP
    hf_file("laion/CLIP-ViT-B-32-laion2B-s34B-b79K", "open_clip_pytorch_model.bin", CLIP)


def florence2():
    """Florence-2 base-ft, the whole Hugging Face repository (code + weights: loaded with trust_remote_code)."""
    if os.path.exists(os.path.join(FLORENCE_DIR, "config.json")):
        print("  have %s" % FLORENCE_DIR)
        return
    from huggingface_hub import snapshot_download
    snapshot_download("microsoft/Florence-2-base-ft", local_dir=FLORENCE_DIR)
    print("  -> %s" % FLORENCE_DIR)


def radio():
    """RADIO v2.5-B + its SigLIP adaptor and text tower: loaded once (torch hub + Hugging Face) into the dense map's
    cache (models.dense_encoder.DENSE_MAP_CACHE), where the service loads them from, offline. In its own process: it
    points torch hub and Hugging Face there before they are imported."""
    load = ("from models import dense_encoder as dense_map\nimport torch\n"
            "torch.hub.list('NVlabs/RADIO', trust_repo=True)   # fetches its code and trusts it (no prompt later)\n"
            "dense_map.load_encoder('cpu')\n"
            "print('  -> ' + dense_map.DENSE_MAP_CACHE)")
    subprocess.run([sys.executable, "-c", load], check=True)


def main():
    os.makedirs(MODELS, exist_ok=True)
    steps = [
        yolov5,
        rfdetr,
        yoloe,
        osnet,
        sam2,
        openclip,
        florence2,
        radio,
    ]
    failed = []
    for step in steps:
        print("== %s: %s" % (step.__name__, step.__doc__.split("\n")[0]), flush=True)
        try:
            step()
        except Exception as e:   # one model failing does not stop the others; the summary lists it
            print("  FAILED %s: %s" % (type(e).__name__, e), flush=True)
            failed.append(step.__name__)
    print("done" + (", FAILED: " + ", ".join(failed) if failed else ": all models ready"))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
