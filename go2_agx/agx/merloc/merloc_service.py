#!/usr/bin/env python3
"""AGX ORIN (host venv or container odin-gpu). OUR helper: MERLoc kept loaded on the GPU, 127.0.0.1:8760.
Same pattern as florence_service.py: the model stays in memory, the ROS 1 relay (merloc_relay.py, in odin-agx) calls it.

    GET  /health                 {"ok": true, "assets": "...", "refs": N, "appearance": bool, "device": "cuda"}
    POST /locate                 body: JPEG bytes; headers:
                                   X-K:     "fx,fy,cx,cy"            (the undistorted image's pinhole)
                                   X-Prior: 16 comma-separated numbers, camera->map 4x4 row-major (optional)
                                 answer: {"inliers", "mode", "refs", "corr", "T_map_cam", "ms"}

    merloc_service.py --assets ~/odin_test/maps/merloc/<map> [--port 8760]
"""
import argparse
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

from merloc_core import Merloc


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--assets", required=True)
    ap.add_argument("--port", type=int, default=8760)
    ap.add_argument("--host", default="127.0.0.1")
    a = ap.parse_args()
    loc = Merloc(a.assets)
    print(f"merloc: {len(loc.rnames)} references from {a.assets} on {loc.dev}", flush=True)

    class H(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def _send(self, code, obj):
            body = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path.startswith("/health"):
                self._send(200, {"ok": True, "assets": a.assets, "refs": len(loc.rnames),
                                 "appearance": loc.netvlad is not None, "device": loc.dev})
            else:
                self._send(404, {"error": "unknown path"})

        def do_POST(self):
            if not self.path.startswith("/locate"):
                return self._send(404, {"error": "unknown path"})
            try:
                n = int(self.headers.get("Content-Length") or 0)
                img = cv2.imdecode(np.frombuffer(self.rfile.read(n), np.uint8), cv2.IMREAD_COLOR)
                if img is None:
                    return self._send(400, {"error": "body is not a JPEG/PNG image"})
                fx, fy, cx, cy = (float(v) for v in self.headers["X-K"].split(","))
                K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]])
                prior = None
                if self.headers.get("X-Prior"):
                    prior = np.array([float(v) for v in self.headers["X-Prior"].split(",")]).reshape(4, 4)
                self._send(200, loc.locate(cv2.cvtColor(img, cv2.COLOR_BGR2RGB), K, prior))
            except (KeyError, ValueError) as e:
                self._send(400, {"error": f"bad request: {e}"})

    srv = ThreadingHTTPServer((a.host, a.port), H)
    print(f"merloc: listening on {a.host}:{a.port}", flush=True)
    srv.serve_forever()


if __name__ == "__main__":
    main()
