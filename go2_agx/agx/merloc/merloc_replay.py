#!/usr/bin/env python3
"""Offline check of merloc_core.py, the code the robot runs: feed a recording's frames in time order, as the relay
would, with the previous fix as the prior (camera only, no odometry), and write the localize.py CSV format so
Datamentors experiments/merloc-localization/go2_align.py score compares it with the 4 Dec runs.

    merloc_replay.py --assets <merloc assets> --images <folder> --qlist queries.txt --out replay.csv [--limit N]
queries.txt: hloc format "name PINHOLE w h fx fy cx cy", names <prefix>_<cam>_<t_ns>.jpg (go2_sfm.py writes it).
"""
import argparse
import csv
from pathlib import Path

import cv2
import numpy as np

from merloc_core import Merloc


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--assets", required=True)
    ap.add_argument("--images", required=True)
    ap.add_argument("--qlist", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--accept", type=int, default=20, help="inliers for a fix to become the next prior (localize.py)")
    ap.add_argument("--max_fail", type=int, default=5)
    a = ap.parse_args()
    loc = Merloc(a.assets)
    rows = [l.split() for l in Path(a.qlist).read_text().splitlines() if l.strip()]
    rows.sort(key=lambda r: int(Path(r[0]).stem.rsplit("_", 1)[1]))
    out, prior, fails = [], None, 0
    for r in rows[:a.limit or None]:
        name, fx, fy, cx, cy = r[0], *map(float, r[4:8])
        img = cv2.cvtColor(cv2.imread(str(Path(a.images) / name)), cv2.COLOR_BGR2RGB)
        K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]])
        res = loc.locate(img, K, prior if fails < a.max_fail else None)
        T = np.array(res["T_map_cam"]) if res["T_map_cam"] is not None else None
        if T is not None and res["inliers"] >= a.accept:
            prior, fails = T, 0
        else:
            fails += 1
        # localize.py convention: camera centre + world->camera quaternion (xyzw), in the splat frame when
        # splat_to_map is the identity (the replay check uses identity assets)
        C, q = [np.nan] * 3, [np.nan] * 4
        if T is not None:
            C = T[:3, 3].tolist()
            Rcw = T[:3, :3].T
            w = np.sqrt(max(1e-12, 1 + np.trace(Rcw))) / 2
            q = [(Rcw[2, 1] - Rcw[1, 2]) / (4 * w), (Rcw[0, 2] - Rcw[2, 0]) / (4 * w), (Rcw[1, 0] - Rcw[0, 1]) / (4 * w), w]
        stem = Path(name).stem.rsplit("_", 2)
        out.append(dict(name=name, cam=int(stem[1]), t_ns=int(stem[2]), mode=res["mode"], refs=res["refs"],
                        corr=res["corr"], inliers=res["inliers"], x=C[0], y=C[1], z=C[2],
                        qx=q[0], qy=q[1], qz=q[2], qw=q[3], retrieval_ms=0.0, total_ms=res["ms"]))
    with open(a.out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(out[0].keys()))
        w.writeheader()
        w.writerows(out)
    ms = np.median([o["total_ms"] for o in out])
    print(f"replay: {sum(o['inliers'] >= 40 for o in out)}/{len(out)} frames >= 40 inliers, median {ms:.0f} ms -> {a.out}")


if __name__ == "__main__":
    main()
