"""The ROS-free, torch-free part of the dense (embedding) semantic map: its keyframe sizes (shared by the node, which
reduces a keyframe before sending it, and the service) and the semantic grid, the map's features in the cells of the
occupancy grid (/map), numpy only.

x, y: the cells of the nav_msgs/OccupancyGrid (its origin, resolution, width, height), so cell (i, j) here is cell
(i, j) of /map. z: bins of z_bin m from z_min (map frame). Only the cells and bins that were seen are stored (sparse):
key = (j * width + i) * z_bins + k, its feature (fp16, the stored feature space of DenseMap) and its weight (how many
observations it averages).

A text is queried with the features of [text] + generic labels (DenseMap.text_features, computed on the GPU once):
relevancy = the softmax of their cosines (x 100, as RayFronts' compute_cos_sim), the text's share. The 2D answer is
the best bin of each cell, aligned with /map.
"""
import os

import numpy as np

ENCODER_SIZE = (512, 640)   # (h, w) of the image the encoder sees: multiples of RADIO's 16 px patch, ~ 1296 x 1600
DEPTH_STRIDE = 4            # the lidar depth image is reduced this much (1296 x 1600 -> 324 x 400): its nearest return
MAX_DEPTH = 8.0             # m: farther lidar returns are sparse and their pixels' features coarse
MIN_RELEVANCY = 0.5         # a cell is the text's when the text beats all the generic labels


class SemanticGrid:
    def __init__(self, origin, resolution, width, height, z_min, z_bin=0.2, z_bins=10):
        """origin: (x, y) of the /map cell (0, 0) corner; z_min: bottom of the lowest bin (map frame)."""
        self.origin, self.res, self.w, self.h = (float(origin[0]), float(origin[1])), float(resolution), width, height
        self.z_min, self.z_bin, self.z_bins = float(z_min), float(z_bin), z_bins
        self.keys = np.zeros(0, np.int64)
        self.feat = np.zeros((0, 0), np.float16)
        self.weight = np.zeros(0, np.float32)

    def fill(self, xyz, feat, weight, vox_size):
        """Voxels (N x 3 centres in the map frame, N x C features, N weights, cubes of vox_size m) -> the grid,
        replacing what it held. A voxel covers every cell and bin its cube overlaps; a cell + bin averages the
        features of its voxels by weight (summed in float32, stored in fp16)."""
        xyz, feat, weight = np.asarray(xyz, np.float64), np.asarray(feat, np.float32), np.asarray(weight, np.float32)
        n = max(1, int(round(vox_size / self.res)))                 # cells per voxel side
        offs = (np.arange(n) - (n - 1) / 2.0) * self.res
        keys, src = [], []
        for dx in offs:
            for dy in offs:
                i = np.floor((xyz[:, 0] + dx - self.origin[0]) / self.res).astype(np.int64)
                j = np.floor((xyz[:, 1] + dy - self.origin[1]) / self.res).astype(np.int64)
                k = np.floor((xyz[:, 2] - self.z_min) / self.z_bin).astype(np.int64)
                ok = (i >= 0) & (i < self.w) & (j >= 0) & (j < self.h) & (k >= 0) & (k < self.z_bins)
                keys.append(((j * self.w + i) * self.z_bins + k)[ok])
                src.append(np.flatnonzero(ok))
        keys, src = np.concatenate(keys), np.concatenate(src)
        order = np.argsort(keys, kind="stable")                      # sums per key: sort + reduceat (ufunc.at is slow)
        keys, src = keys[order], src[order]
        starts = np.flatnonzero(np.r_[True, keys[1:] != keys[:-1]])
        w = weight[src]
        self.keys = keys[starts]
        self.weight = np.add.reduceat(w, starts).astype(np.float32)
        acc = np.add.reduceat(feat[src] * w[:, None], starts, axis=0)
        self.feat = (acc / np.maximum(self.weight, 1e-9)[:, None]).astype(np.float16)

    def cells(self):
        """(i, j, k) of the stored entries."""
        k = self.keys % self.z_bins
        ij = self.keys // self.z_bins
        return ij % self.w, ij // self.w, k

    def relevancy(self, query_feats, chunk=200000):
        """(1 + negatives) x C features of [text] + generic labels -> the relevancy of each stored entry, in [0, 1]."""
        q = np.asarray(query_feats, np.float32)
        q = q / np.linalg.norm(q, axis=1, keepdims=True)
        out = np.empty(len(self.keys), np.float32)
        for a in range(0, len(self.keys), chunk):
            f = self.feat[a:a + chunk].astype(np.float32)
            s = 100.0 * (f / np.maximum(np.linalg.norm(f, axis=1, keepdims=True), 1e-9)) @ q.T
            s = np.exp(s - s.max(axis=1, keepdims=True))
            out[a:a + chunk] = s[:, 0] / s.sum(axis=1)
        return out

    def relevancy_map(self, r):
        """Entry relevancies -> height x width float32: the best bin of each /map cell (-1 = never seen)."""
        m = np.full(self.h * self.w, -1.0, np.float32)
        cell = self.keys // self.z_bins                              # sorted (keys are): one reduceat per cell
        if len(cell):
            starts = np.flatnonzero(np.r_[True, cell[1:] != cell[:-1]])
            m[cell[starts]] = np.maximum.reduceat(np.asarray(r, np.float32), starts)
        return m.reshape(self.h, self.w)

    def occupancy_data(self, rmap):
        """A relevancy map -> nav_msgs/OccupancyGrid data (row-major from the origin corner, as /map): 0-100, -1 =
        never seen. Published with /map's info, it overlays /map cell for cell."""
        return np.where(rmap < 0, -1, np.round(np.clip(rmap, 0, 1) * 100)).astype(np.int8).ravel()

    def goal(self, rmap, radius=0.5):
        """Where the text is: the relevant cells (>= MIN_RELEVANCY) with the most relevancy within radius m (the
        densest region, not one stray cell) -> ((x, y) their weighted centroid, best relevancy there), or None."""
        rel = np.where(rmap >= MIN_RELEVANCY, rmap, 0.0)
        if not rel.any():
            return None
        n = max(1, int(round(radius / self.res)))
        c = np.pad(rel, ((n + 1, n), (n + 1, n))).cumsum(0).cumsum(1)            # box sums with an integral image
        dense = c[2 * n + 1:, 2 * n + 1:] - c[:-2 * n - 1, 2 * n + 1:] - c[2 * n + 1:, :-2 * n - 1] + c[:-2 * n - 1, :-2 * n - 1]
        j, i = np.unravel_index(int(dense.argmax()), dense.shape)
        win = rel[max(0, j - n):j + n + 1, max(0, i - n):i + n + 1]
        jj, ii = np.mgrid[max(0, j - n):j + n + 1, max(0, i - n):i + n + 1]
        x = self.origin[0] + (np.average(ii, weights=win) + 0.5) * self.res
        y = self.origin[1] + (np.average(jj, weights=win) + 0.5) * self.res
        return (float(x), float(y)), float(win.max())

    def save(self, path):
        """To path (.npz), written to a temporary file first: a crash never leaves half a map."""
        path = str(path)
        with open(path + ".tmp", "wb") as f:
            np.savez_compressed(f, keys=self.keys, feat=self.feat, weight=self.weight,
                                geometry=np.array([self.origin[0], self.origin[1], self.res, self.w, self.h,
                                                   self.z_min, self.z_bin, self.z_bins]))
        os.replace(path + ".tmp", path)

    @classmethod
    def load(cls, path):
        d = np.load(path)
        ox, oy, res, w, h, z_min, z_bin, z_bins = d["geometry"]
        g = cls((ox, oy), res, int(w), int(h), z_min, z_bin, int(z_bins))
        g.keys, g.feat, g.weight = d["keys"], d["feat"], d["weight"]
        return g
