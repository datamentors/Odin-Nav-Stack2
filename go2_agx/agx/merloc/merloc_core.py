#!/usr/bin/env python3
"""MERLoc on one camera frame: rendered splat references picked by pose, ALIKED + LightGlue, PnP + RANSAC.
OUR helper (not upstream). Used by merloc_service.py (on the robot) and merloc_replay.py (offline check).

Method and numbers: Datamentors experiments/merloc-localization (README, "Stage 2 offline", 4 Dec 2026): a Go2
recording in the HQ lab, 557/588 frames located, median 5.5 cm, with the same retrieval rules as here.

Assets folder (merloc_build.sh), all in the SPLAT frame except splat_to_map:
    manifest.json   {"splat_to_map": 4x4 Sim(3), "ref_feats": "feats_1024.h5", "ref_points": "points3d_1024.h5",
                     "camera_height_m": ..., "source": ...}
    poses.npz       names, C [N,3] camera centres, R_cw [N,3,3] world->camera (OpenCV axes), K
    feats_*.h5      per reference: keypoints, descriptors, image_size (hloc format, ALIKED-n16)
    points3d_*.h5   per reference: p3d [M,3], valid [M]  (keypoints lifted with the rendered depth)
    global.h5       optional: NetVLAD per reference, for a fix without a prior (needs hloc installed)

Poses in and out are in the MAP frame (the ONS2 map), as 4x4 camera->map with OpenCV camera axes
(x right, y down, z forward).
"""
from __future__ import annotations

import json
import time
from pathlib import Path

import cv2
import h5py
import numpy as np
import torch
from scipy.spatial import cKDTree


def load_feats(path: Path, names: list[str]) -> dict:
    out = {}
    with h5py.File(path, "r") as F:
        for n in names:
            g = F[n]
            kp = g["keypoints"][()].astype(np.float32)
            de = g["descriptors"][()].astype(np.float32)
            if de.shape[0] != kp.shape[0]:
                de = de.T
            out[n] = (kp, de, g["image_size"][()].astype(np.float32))
    return out


class Merloc:
    """Paper rules (Sec. III): references within R of the prior, ranked by viewing-direction cosine (top P), then
    the K nearest; appearance retrieval (NetVLAD) when there is no prior or too few references near it."""

    def __init__(self, assets: str | Path, device: str | None = None, R: float = 1.5, P: int = 64, K: int = 4,
                 min_per_ref: int = 15, max_error_px: float = 4.0, query_kpts: int = 2048, resize: int = 1024):
        self.dir = Path(assets)
        man = json.loads((self.dir / "manifest.json").read_text())
        self.manifest = man
        M = np.asarray(man.get("splat_to_map", np.eye(4).tolist()), dtype=np.float64)
        self.s = float(np.cbrt(np.linalg.det(M[:3, :3])))
        self.R_sm, self.t_sm = M[:3, :3] / self.s, M[:3, 3]           # p_map = s R p_splat + t
        self.R, self.P, self.K, self.min_per_ref, self.max_error = R, P, K, min_per_ref, max_error_px
        self.resize = resize
        self.dev = device or ("cuda" if torch.cuda.is_available() else "cpu")

        P_ = np.load(self.dir / "poses.npz")
        self.rnames = [n + ".jpg" for n in P_["names"].tolist()]
        self.rC, rR = P_["C"].astype(np.float64), P_["R_cw"].astype(np.float64)
        self.rfwd = rR[:, 2, :]
        self.tree = cKDTree(self.rC)
        self.rfeat = load_feats(self.dir / man.get("ref_feats", "feats.h5"), self.rnames)
        with h5py.File(self.dir / man.get("ref_points", "points3d.h5"), "r") as F:
            self.r3d = {n: (F[n]["p3d"][()].astype(np.float64), F[n]["valid"][()]) for n in self.rnames}

        from lightglue import ALIKED, LightGlue
        self.extractor = ALIKED(model_name="aliked-n16", max_num_keypoints=query_kpts).eval().to(self.dev)
        self.matcher = LightGlue(features="aliked").eval().to(self.dev)

        self.rglob, self.netvlad = None, None
        if (self.dir / "global.h5").is_file():
            try:
                from hloc.extractors.netvlad import NetVLAD
                with h5py.File(self.dir / "global.h5", "r") as F:
                    g = np.stack([F[n]["global_descriptor"][()].astype(np.float32) for n in self.rnames])
                self.rglob = g / np.linalg.norm(g, axis=1, keepdims=True)
                self.netvlad = NetVLAD({"model_name": "VGG16-NetVLAD-Pitts30K", "whiten": True}).eval().to(self.dev)
            except Exception as e:  # noqa: BLE001  (no hloc: fixes need a prior)
                print(f"merloc: no appearance retrieval ({e}); a prior is needed for every fix", flush=True)
        self.lock = __import__("threading").Lock()

    # -- frames ---------------------------------------------------------------------------------------------
    def to_splat(self, T_map_cam: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Camera centre and forward axis in the splat frame."""
        C_m, f_m = T_map_cam[:3, 3], T_map_cam[:3, 2]
        return self.R_sm.T @ (C_m - self.t_sm) / self.s, self.R_sm.T @ f_m

    def to_map(self, R_cw_splat: np.ndarray, C_splat: np.ndarray) -> np.ndarray:
        T = np.eye(4)
        T[:3, :3] = self.R_sm @ R_cw_splat.T
        T[:3, 3] = self.s * self.R_sm @ C_splat + self.t_sm
        return T

    # -- one frame ------------------------------------------------------------------------------------------
    def _candidates(self, prior, image_t):
        if prior is not None:
            C, fwd = self.to_splat(prior)
            near = self.tree.query_ball_point(C, self.R / self.s)
            if len(near) >= self.K:
                near = np.array(near)
                top = near[np.argsort(-(self.rfwd[near] @ fwd))[:self.P]]
                d = np.linalg.norm(self.rC[top] - C, axis=1)
                return top[np.argsort(d)[:self.K]].tolist(), "pose"
        if self.netvlad is None:
            return [], "no-prior"
        with torch.no_grad():
            g = self.netvlad({"image": image_t})["global_descriptor"][0].cpu().numpy()
        g /= np.linalg.norm(g)
        return np.argsort(-(self.rglob @ g))[:self.K].tolist(), "appearance"

    def locate(self, image_rgb: np.ndarray, K: np.ndarray, prior: np.ndarray | None = None) -> dict:
        """image_rgb HxWx3 uint8 (undistorted pinhole), K 3x3, prior 4x4 camera->map or None.
        Returns {inliers, mode, refs, corr, T_map_cam (4x4 list or None), ms}."""
        t0 = time.perf_counter()
        h, w = image_rgb.shape[:2]
        img = torch.from_numpy(image_rgb).permute(2, 0, 1).float().div(255)[None].to(self.dev)
        with self.lock, torch.no_grad():
            feats = self.extractor.extract(img[0], resize=self.resize)
            cand, mode = self._candidates(prior, img)
            kq = feats["keypoints"][0].cpu().numpy()
            p2, p3 = [], []
            for ri in cand:
                rn = self.rnames[ri]
                kr, dr, sr = self.rfeat[rn]
                fr = {"keypoints": torch.from_numpy(kr)[None].to(self.dev),
                      "descriptors": torch.from_numpy(dr)[None].to(self.dev),
                      "image_size": torch.from_numpy(sr)[None].to(self.dev)}
                fq = {"keypoints": feats["keypoints"], "descriptors": feats["descriptors"],
                      "image_size": torch.tensor([[w, h]], dtype=torch.float32, device=self.dev)}
                m = self.matcher({"image0": fq, "image1": fr})["matches"][0].cpu().numpy()
                if len(m) == 0:
                    continue
                pts, valid = self.r3d[rn]
                m = m[valid[m[:, 1]]]
                if len(m) < self.min_per_ref:
                    continue
                p2.append(kq[m[:, 0]])
                p3.append(pts[m[:, 1]])
        out = {"inliers": 0, "mode": mode, "refs": len(cand), "corr": int(sum(len(x) for x in p2)), "T_map_cam": None}
        if p2 and out["corr"] >= 6:
            p2c, p3c = np.concatenate(p2).astype(np.float64), np.concatenate(p3).astype(np.float64)
            ok, rvec, tvec, inl = cv2.solvePnPRansac(p3c, p2c, K.astype(np.float64), None, iterationsCount=1000,
                                                     reprojectionError=self.max_error, confidence=0.9999,
                                                     flags=cv2.SOLVEPNP_SQPNP)
            if ok and inl is not None and len(inl) >= 6:
                i = inl[:, 0]
                rvec, tvec = cv2.solvePnPRefineLM(p3c[i], p2c[i], K.astype(np.float64), None, rvec, tvec)
                R_cw = cv2.Rodrigues(rvec)[0]
                C = (-R_cw.T @ tvec).ravel()
                out.update(inliers=int(len(i)), T_map_cam=self.to_map(R_cw, C).tolist())
        out["ms"] = round((time.perf_counter() - t0) * 1000, 1)
        return out


def pose_delta(A: np.ndarray, B: np.ndarray) -> tuple[float, float]:
    """(metres, degrees) between two 4x4 poses."""
    dR = A[:3, :3].T @ B[:3, :3]
    ang = np.degrees(np.arccos(np.clip((np.trace(dR) - 1) / 2, -1, 1)))
    return float(np.linalg.norm(A[:3, 3] - B[:3, 3])), float(ang)
