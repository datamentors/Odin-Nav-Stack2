"""Client of the GPU services on 127.0.0.1 (detector/detector_service.py, detector/dense_map_service.py): JSON answers."""
import json
import urllib.request


class Service:
    def __init__(self, url):
        self.url = url

    def get(self, path, timeout=3):
        return json.loads(urllib.request.urlopen(self.url + path, timeout=timeout).read())

    def post(self, path, data, headers=None, timeout=5):
        req = urllib.request.Request(self.url + path, data=data, headers=headers or {}, method="POST")
        return json.loads(urllib.request.urlopen(req, timeout=timeout).read())

    def post_json(self, path, obj, timeout=5):
        return self.post(path, json.dumps(obj).encode(), {"Content-Type": "application/json"}, timeout)
