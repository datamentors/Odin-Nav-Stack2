#!/usr/bin/env python3
"""GPU dense map service: RayFronts' voxel map of the camera views (dense_map.py) and its semantic grid in the /map
cells (perception_core/semantic_grid.py), behind one HTTP API on 127.0.0.1. Runs next to detector_service.py: container odin-gpu,
the same venv, with RayFronts (the submodule go2_agx/third_party/RayFronts) and perception_core on PYTHONPATH; the ROS
side (dense_map_node.py, Python 3.8, container odin-agx) sends it keyframes. Started by start_dense_map_agx.sh
(process densesvc):

  dense_map_service.py

API.
  GET  /health   "ok <frames> frames | <voxels> voxels | <ms> ms/frame"
  POST /frame    body: the BGR uint8 image then its depth image (float32 m, same pixels); headers X-Shape "h,w",
                 X-Pose "tx,ty,tz,qx,qy,qz,qw" (map <- camera optical frame), X-K "fx,fy,cx,cy,skew"  -> {"voxels"}
  POST /map      JSON nav_msgs/OccupancyGrid info {"origin": [x, y], "resolution", "width", "height"}: the cells of
                 the semantic grid (the grid is rebuilt on the next query)                         -> {"ok"}
  POST /query    JSON {"text": "suitcase"} -> {"text", "goal": [x, y] | null, "best", "relevant_cells",
                 "data": base64 int8 height x width, OccupancyGrid data aligned with /map: relevancy 0-100, -1 unseen}
  POST /save     JSON {"dir": "..."}: semantic_grid.npz (+ the voxel map dense_map.pt) -> {"ok", "files"}
  POST /clear    forgets the map -> {"ok"}
"""
import base64
import json
import os
import time
import urllib.parse

import numpy as np

from dense_map import DenseMap, pose_matrix
from http_service import JsonHandler, on_model_thread, serve as serve_http
from perception_core.semantic_grid import SemanticGrid

PORT = 8760
Z_BIN, Z_RANGE = 0.2, 2.4    # m: height bins of the grid, from the floor up
FLOOR_PERCENTILE = 2.0       # the floor: this percentile of the voxel heights


class DenseMapService:
    def __init__(self):
        self.dm, self.geometry, self.grid, self.stale = None, None, None, True
        self.frames, self.ms = 0, 0.0

    def frame(self, img, depth, pose, K):
        t0 = time.time()
        if self.dm is None:
            self.dm = DenseMap(K, img.shape[:2])
        self.dm.add_frame(img, depth, pose)
        self.frames += 1
        self.ms += 1000 * (time.time() - t0)
        self.stale = True
        return {"voxels": self.voxels()}

    def voxels(self):
        return 0 if self.dm is None or self.dm.map.is_empty() else int(self.dm.map.global_vox_xyz.shape[0])

    def set_map(self, info):
        g = (tuple(info["origin"]), float(info["resolution"]), int(info["width"]), int(info["height"]))
        if g != self.geometry:
            self.geometry, self.stale = g, True
        return {"ok": True}

    def _grid(self):
        """The semantic grid of the current voxels in the /map cells (rebuilt when frames or /map changed)."""
        if self.stale or self.grid is None:
            z = self.dm.map.global_vox_xyz[:, 2]
            floor = float(np.percentile(z.cpu().numpy(), FLOOR_PERCENTILE))
            (ox, oy), res, w, h = self.geometry
            self.grid = self.dm.to_grid(SemanticGrid((ox, oy), res, w, h, z_min=floor - Z_BIN / 2, z_bin=Z_BIN,
                                                     z_bins=int(round(Z_RANGE / Z_BIN))))
            self.stale = False
        return self.grid

    def query(self, text):
        if self.geometry is None or self.voxels() == 0:
            raise ValueError("no map yet (%s)" % ("no /map" if self.geometry is None else "no frames"))
        g = self._grid()
        rmap = g.relevancy_map(g.relevancy(self.dm.text_features(text).cpu().numpy()))
        goal = g.goal(rmap)
        return {"text": text, "goal": [round(v, 3) for v in goal[0]] if goal else None,
                "best": round(float(rmap.max()), 3), "relevant_cells": int((rmap >= 0.5).sum()),
                "data": base64.b64encode(g.occupancy_data(rmap).tobytes()).decode()}

    def save(self, d):
        if self.voxels() == 0 or self.geometry is None:
            return {"ok": False, "files": []}
        os.makedirs(d, exist_ok=True)
        files = [os.path.join(d, "semantic_grid.npz"), os.path.join(d, "dense_map.pt")]
        self._grid().save(files[0])
        self.dm.save(files[1])
        return {"ok": True, "files": files}

    def clear(self):
        self.dm, self.grid, self.stale, self.frames, self.ms = None, None, True, 0, 0.0
        return {"ok": True}

    def health(self):
        return "ok %d frames | %d voxels | %.0f ms/frame" % (self.frames, self.voxels(), self.ms / max(1, self.frames))


def serve(svc, port):
    class H(JsonHandler):
        def _frame(self):
            h, w = [int(v) for v in self.headers["X-Shape"].split(",")]
            body = self._body()
            img = np.frombuffer(body, np.uint8, h * w * 3).reshape(h, w, 3)
            depth = np.frombuffer(body, np.float32, h * w, offset=h * w * 3).reshape(h, w)
            p = [float(v) for v in self.headers["X-Pose"].split(",")]
            fx, fy, cx, cy, skew = [float(v) for v in self.headers["X-K"].split(",")]
            return img, depth, pose_matrix(p[:3], p[3:]), {"fx": fx, "fy": fy, "cx": cx, "cy": cy, "skew": skew}

        def do_GET(self):
            if urllib.parse.urlparse(self.path).path == "/health":
                return self._send(200, svc.health(), "text/plain")
            self._send(404, {})

        def do_POST(self):
            p = urllib.parse.urlparse(self.path).path
            try:
                if p == "/frame":
                    return self._send(200, on_model_thread(svc.frame, *self._frame()))
                if p == "/map":
                    return self._send(200, on_model_thread(svc.set_map, json.loads(self._body())))
                if p == "/query":
                    return self._send(200, on_model_thread(svc.query, json.loads(self._body())["text"]))
                if p == "/save":
                    return self._send(200, on_model_thread(svc.save, json.loads(self._body())["dir"]))
                if p == "/clear":
                    return self._send(200, on_model_thread(svc.clear))
                self._send(404, {})
            except Exception as e:   # never kill the service on one bad request
                self._send(500, {"error": "%s: %s" % (type(e).__name__, e)})

    serve_http(H, port, "Dense map service")


if __name__ == "__main__":
    serve(DenseMapService(), PORT)
