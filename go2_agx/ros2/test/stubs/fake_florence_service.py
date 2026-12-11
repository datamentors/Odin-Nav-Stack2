#!/usr/bin/env python3
"""Stand-in for florence_service.py (:8740), same HTTP API, no model. It takes its photo stamp from the
frame server (:8730 GET /latest.jpg, header X-Frame-Stamp-Ns) like the real service does, and 'finds'
one person at the box the fake YOLO uses.  GET /run?q=..., GET /last"""
import json
import sys
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

LAST = {}


def photo_stamp_ns():
    try:
        r = urllib.request.urlopen("http://127.0.0.1:8730/latest.jpg", timeout=2)
        r.read()
        return int(r.headers.get("X-Frame-Stamp-Ns")), r.headers
    except Exception:  # noqa: BLE001
        return time.time_ns(), None


class H(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype="text/plain; charset=utf-8"):
        body = body.encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        u = urlparse(self.path)
        if u.path == "/last":
            return self._send(200, json.dumps(LAST), "application/json")
        if u.path != "/run":
            return self._send(404, "{}")
        q = parse_qs(u.query).get("q", [""])[0].strip()
        word = q.split()[-1].lower() if q else ""
        if q.lower().startswith(("describe", "show", "help", "check", "all")):
            return self._send(200, "(fake Florence-2: '%s' not implemented)" % q)
        stamp_ns, hdr = photo_stamp_ns()
        if word != "person":
            LAST.clear()
            LAST.update(phrase=word, time=time.time(), stamp_ns=stamp_ns, seq=LAST.get("seq", 0) + 1,
                        width=1600, height=1296, objects=[])
            return self._send(200, 'Nothing found for "%s".' % word)
        LAST.clear()
        LAST.update(phrase="person", time=time.time(), stamp_ns=stamp_ns, seq=1, width=1600, height=1296,
                    frame_server=bool(hdr), objects=[{"label": "person", "x0": 700.0, "y0": 300.0, "x1": 900.0,
                                                      "y1": 1100.0, "n": 1, "name": "person 1", "angle_deg": -1.0,
                                                      "direction": "ahead", "row": 1}])
        self._send(200, 'Found 1 "person" (numbers: closest row first, left to right):\n'
                        "  #1  person 1           ahead          row 1, box 200 px wide\n"
                        "Next: describe N | show | another word to search again (0.1 s)")


if __name__ == "__main__":
    ThreadingHTTPServer(("127.0.0.1", int(sys.argv[1]) if len(sys.argv) > 1 else 8740), H).serve_forever()
