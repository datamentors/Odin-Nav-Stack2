"""The HTTP side shared by the GPU services (detector_service.py, semantic_map_embed_service.py): a route table
{path: fn(request) -> JSON-able (or str: text/plain)} served on 127.0.0.1, a 404 for unknown paths, a 500 with the error
for a failing request (the service keeps running), and one thread for the model work.

All model work runs on ONE long-lived thread (on_model_thread): Ultralytics (YOLOE) sets its predictor up again on
every new thread (~1 s), and the HTTP server answers each request on a new thread. CUDA state stays on one thread for
the others too. The client side is perception_core/service.py."""
import concurrent.futures
import json
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

MODEL_THREAD = concurrent.futures.ThreadPoolExecutor(max_workers=1, thread_name_prefix="model")


def on_model_thread(fn, *a, **k):
    return MODEL_THREAD.submit(fn, *a, **k).result()


class Request:
    """What a route gets: the query parameters, the headers and the body (read once into a writable buffer)."""

    def __init__(self, query, headers, body):
        self.query, self.headers, self.body = query, headers, body

    def json(self):
        return json.loads(bytes(self.body) or b"{}")

    def array(self, dtype, shape, offset=0):
        """A numpy view of the body (writable: trackers may write into the image)."""
        return np.frombuffer(self.body, dtype, int(np.prod(shape)), offset).reshape(shape)

    def image(self):
        """The body as a BGR uint8 image of the header X-Shape "h,w"."""
        h, w = [int(v) for v in self.headers.get("X-Shape", "").split(",")]
        return self.array(np.uint8, (h, w, 3))


def serve(name, port, get, post):
    """Serves the routes until the process ends. get / post: {path: fn(Request)}."""
    class H(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *a):
            pass

        def _send(self, code, body):
            text = isinstance(body, str)
            data = (body if text else json.dumps(body)).encode()
            self.send_response(code)
            self.send_header("Content-Type", "text/plain" if text else "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def _body(self):
            buf = bytearray(int(self.headers.get("Content-Length", "0")))
            view, got = memoryview(buf), 0
            while got < len(buf):
                n = self.rfile.readinto(view[got:])
                if not n:
                    raise ValueError("short body")
                got += n
            return buf

        def _route(self, routes):
            u = urllib.parse.urlparse(self.path)
            fn = routes.get(u.path)
            if fn is None:
                return self._send(404, {})
            try:
                req = Request({k: v[0] for k, v in urllib.parse.parse_qs(u.query).items()}, self.headers,
                              self._body() if self.command == "POST" else bytearray())
                self._send(200, fn(req))
            except Exception as e:   # never kill the service on one bad request
                self._send(500, {"error": "%s: %s" % (type(e).__name__, e)})

        def do_GET(self):
            self._route(get)

        def do_POST(self):
            self._route(post)

    print("%s listening on 127.0.0.1:%d" % (name, port), flush=True)
    ThreadingHTTPServer(("127.0.0.1", port), H).serve_forever()
