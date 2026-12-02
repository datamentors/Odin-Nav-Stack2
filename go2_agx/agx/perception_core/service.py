"""Client of the GPU services on 127.0.0.1 (services/*_service.py, florence_service.py): JSON answers, and their
ports (one table for the services, the nodes and start scripts' health checks: agx_lib.sh has the same numbers)."""
import json
import urllib.request

PORTS = {"florence": 8740, "detector": 8750, "semantic_map_embed": 8760}


class Service:
    def __init__(self, name):
        self.url = "http://127.0.0.1:%d" % PORTS[name]

    def get(self, path, timeout=3):
        return json.loads(urllib.request.urlopen(self.url + path, timeout=timeout).read())

    def post(self, path, data, headers=None, timeout=5):
        req = urllib.request.Request(self.url + path, data=data, headers=headers or {}, method="POST")
        return json.loads(urllib.request.urlopen(req, timeout=timeout).read())

    def post_json(self, path, obj, timeout=5):
        return self.post(path, json.dumps(obj).encode(), {"Content-Type": "application/json"}, timeout)
