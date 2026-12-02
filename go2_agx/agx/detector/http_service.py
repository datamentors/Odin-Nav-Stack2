"""The HTTP side shared by the GPU services (detector_service.py, dense_map_service.py): a JSON request handler, one
thread for the model (CUDA work in order, whatever the request threads), and the server on 127.0.0.1."""
import concurrent.futures
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

MODEL_THREAD = concurrent.futures.ThreadPoolExecutor(max_workers=1, thread_name_prefix="model")


def on_model_thread(fn, *a, **k):
    return MODEL_THREAD.submit(fn, *a, **k).result()


class JsonHandler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype="application/json"):
        body = (body if isinstance(body, str) else json.dumps(body)).encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _body(self):
        return self.rfile.read(int(self.headers.get("Content-Length", "0")))


def serve(handler, port, name):
    print("%s listening on 127.0.0.1:%d" % (name, port), flush=True)
    ThreadingHTTPServer(("127.0.0.1", port), handler).serve_forever()
