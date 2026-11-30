#!/usr/bin/env python3
"""Stand-in for yolo_gpu_service.py (:8750), same HTTP API, no model: always one person box (and one
'airplane' box that the detector must drop: it is in its ignore list).
  GET /names, GET /health, POST /infer?conf=&iou= (body = letterboxed BGR, header X-Shape: h,w)"""
import json
import sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

NAMES = {"0": "person", "4": "airplane", "56": "chair"}
PERSON = (700, 300, 900, 1100)            # in the 1600x1296 image (synth_sensors.py draws it, depth 2.0 m)


class H(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype="application/json"):
        body = body.encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        p = urlparse(self.path).path
        if p == "/names":
            return self._send(200, json.dumps(NAMES))
        if p == "/health":
            return self._send(200, "ok fake-yolo 0 ms/img", "text/plain")
        self._send(404, "{}")

    def do_POST(self):
        if urlparse(self.path).path != "/infer":
            return self._send(404, "{}")
        h, w = [int(v) for v in self.headers.get("X-Shape").split(",")]
        n = int(self.headers.get("Content-Length", "0"))
        data = self.rfile.read(n)
        if len(data) != h * w * 3:
            return self._send(500, json.dumps({"error": "bad size"}))
        r = min(h / 1296.0, w / 1600.0)                      # letterbox of the 1600x1296 image
        dw, dh = (w - 1600 * r) / 2, (h - 1296 * r) / 2
        x1, y1, x2, y2 = PERSON
        rows = [[x1 * r + dw, y1 * r + dh, x2 * r + dw, y2 * r + dh, 0.88, 0.0],
                [10.0, 10.0, 60.0, 40.0, 0.5, 4.0]]
        self._send(200, json.dumps(rows))


if __name__ == "__main__":
    ThreadingHTTPServer(("127.0.0.1", int(sys.argv[1]) if len(sys.argv) > 1 else 8750), H).serve_forever()
