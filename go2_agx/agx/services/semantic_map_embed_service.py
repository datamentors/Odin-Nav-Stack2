#!/usr/bin/env python3
"""GPU service of the dense (embedding) semantic map: RayFronts' voxel map of the keyframes (models/dense_encoder.py)
and its semantic grid in the /map cells (perception_core/semantic_grid.py), behind one HTTP API on 127.0.0.1. Runs
next to detector_service.py (container odin-gpu, the same venv); the ROS side (nodes/semantic_map_embed_node.py,
Python 3.8, container odin-agx) sends it keyframes. Started by start_semantic_map_embed_agx.sh (process embedsvc),
from ~/odin_test with RayFronts on PYTHONPATH:

  python -m services.semantic_map_embed_service

API (docs/SEMANTIC_MAP_EMBED.md):
  GET  /health   "ok <frames> frames | <voxels> voxels | <ms> ms/frame"
  POST /frame    body: the BGR uint8 image (X-Shape "h,w", any size: the encoder's is semantic_grid.ENCODER_SIZE)
                 then its reduced lidar depth (float16 m, NaN = none, X-Depth "h,w"); X-Pose "tx,ty,tz,qx,qy,qz,qw"
                 (map <- camera optical frame), X-K "fx,fy,cx,cy,skew" of the depth image  -> {"voxels"}
  POST /map      JSON OccupancyGrid info {"origin": [x, y], "resolution", "width", "height"}: the grid's cells
  POST /query    JSON {"text"} -> {"text", "goal": [x, y] | null, "best", "relevant_cells", "data": base64 int8
                 height x width, OccupancyGrid data with /map's geometry: relevancy 0-100, -1 never seen}
  POST /save     JSON {"dir"}: semantic_grid.npz and the voxel map dense_map.pt there -> {"files"}
  POST /clear    forgets the map
"""
import base64
import os
import time

import numpy as np

from models.dense_encoder import DenseMap
from perception_core.geometry import pose_matrix
from perception_core.semantic_grid import MIN_RELEVANCY, SemanticGrid
from perception_core.service import PORTS
from services.http_service import on_model_thread, serve

Z_BIN, Z_RANGE = 0.2, 2.4    # m: height bins of the grid, from the floor up
FLOOR_PERCENTILE = 2.0       # the floor: this percentile of the voxel heights
GRID_REFRESH_S = 5.0         # the grid is rebuilt from the voxels at most this often (a rebuild takes seconds)


class SemanticMapEmbed:
    def __init__(self):
        self.dm, self.geometry, self.grid, self.built = None, None, None, 0.0
        self.frames, self.ms, self.new = 0, 0.0, False

    def frame(self, req):
        h, w = [int(v) for v in req.headers["X-Shape"].split(",")]
        dh, dw = [int(v) for v in req.headers["X-Depth"].split(",")]
        img = req.array(np.uint8, (h, w, 3))
        depth = req.array(np.float16, (dh, dw), offset=h * w * 3)
        p = [float(v) for v in req.headers["X-Pose"].split(",")]
        t0 = time.time()
        if self.dm is None:
            k = dict(zip(("fx", "fy", "cx", "cy", "skew"), (float(v) for v in req.headers["X-K"].split(","))))
            self.dm = DenseMap(k)
        self.dm.add_frame(img, depth, pose_matrix(p[:3], p[3:]))
        self.frames, self.ms, self.new = self.frames + 1, self.ms + 1000 * (time.time() - t0), True
        return {"voxels": self.dm.voxel_count()}

    def set_map(self, info):
        g = (tuple(info["origin"]), float(info["resolution"]), int(info["width"]), int(info["height"]))
        if g != self.geometry:
            self.geometry, self.grid = g, None
        return {"ok": True}

    def _grid(self):
        """The semantic grid of the voxels in the /map cells: rebuilt when /map changed, or when new keyframes came
        and the last build is GRID_REFRESH_S old."""
        if self.grid is None or (self.new and time.time() - self.built > GRID_REFRESH_S):
            floor = float(np.percentile(self.dm.heights(), FLOOR_PERCENTILE))
            (ox, oy), res, w, h = self.geometry
            self.grid = self.dm.to_grid(SemanticGrid((ox, oy), res, w, h, z_min=floor - Z_BIN / 2, z_bin=Z_BIN,
                                                     z_bins=int(round(Z_RANGE / Z_BIN))))
            self.built, self.new = time.time(), False
        return self.grid

    def query(self, text):
        if self.geometry is None or self.dm is None or not self.dm.voxel_count():
            raise ValueError("no map yet (%s)" % ("no /map" if self.geometry is None else "no keyframes"))
        g = self._grid()
        rmap = g.relevancy_map(g.relevancy(self.dm.text_features(text)))
        goal = g.goal(rmap)
        return {"text": text, "goal": [round(v, 3) for v in goal[0]] if goal else None,
                "best": round(float(rmap.max()), 3), "relevant_cells": int((rmap >= MIN_RELEVANCY).sum()),
                "data": base64.b64encode(g.occupancy_data(rmap).tobytes()).decode()}

    def save(self, d):
        if self.geometry is None or self.dm is None or not self.dm.voxel_count():
            return {"files": []}
        os.makedirs(d, exist_ok=True)
        files = [os.path.join(d, "semantic_grid.npz"), os.path.join(d, "dense_map.pt")]
        self._grid().save(files[0])
        self.dm.save(files[1])
        return {"files": files}

    def clear(self):
        self.__init__()
        return {"ok": True}

    def health(self):
        n = self.dm.voxel_count() if self.dm else 0
        return "ok %d frames | %d voxels | %.0f ms/frame" % (self.frames, n, self.ms / max(1, self.frames))


if __name__ == "__main__":
    svc = SemanticMapEmbed()
    serve("Semantic map (embedding) service", PORTS["semantic_map_embed"],
          get={"/health": lambda req: svc.health()},
          post={"/frame": lambda req: on_model_thread(svc.frame, req),
                "/map": lambda req: on_model_thread(svc.set_map, req.json()),
                "/query": lambda req: on_model_thread(svc.query, req.json()["text"]),
                "/save": lambda req: on_model_thread(svc.save, req.json()["dir"]),
                "/clear": lambda req: on_model_thread(svc.clear)})
