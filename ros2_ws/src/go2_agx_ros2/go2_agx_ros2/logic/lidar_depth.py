"""Sparse depth image from the Odin's raw lidar cloud: pure logic, no ROS.

The vendor depth completion (odin_ros_driver pcd2depth) is heavy and, on the G1's Orin NX, did not publish. The
detectors only need a metric depth image in the undistorted camera's pixels (they take a low percentile of the valid
pixels inside each box), so the raw cloud is projected through the calibrated lidar->camera transform and each point is
splatted over a small block to make the image dense enough for small boxes. Nearest point wins per pixel.
"""
import re

import numpy as np


def parse_tcl(txt):
    """Tcl_0 (lidar -> optical camera, 4x4) of the Odin1 calib.yaml -> 4x4 float array."""
    m = re.search(r"^Tcl_0:\s*\[([^\]]*)\]", txt, re.M)
    if not m:
        raise ValueError("no Tcl_0 in the calibration")
    vals = [float(v) for v in m.group(1).replace("\n", " ").split(",") if v.strip()]
    if len(vals) != 16:
        raise ValueError("Tcl_0 has %d values, not 16" % len(vals))
    return np.array(vals, dtype=np.float64).reshape(4, 4)


def project_cloud(xyz, tcl, K, width, height, splat=2, min_z=0.15, max_z=40.0):
    """xyz: Nx3 lidar points (m). Returns HxW float32 depth (z along the optical axis, m), NaN where nothing."""
    pts = np.asarray(xyz, dtype=np.float64)
    pts = pts[np.isfinite(pts).all(axis=1)]
    cam = pts @ tcl[:3, :3].T + tcl[:3, 3]
    z = cam[:, 2]
    ok = (z > min_z) & (z < max_z)
    cam, z = cam[ok], z[ok]
    my = cam[:, 1] / z
    mx = cam[:, 0] / z
    v = K["fy"] * my + K["cy"]
    u = K["fx"] * mx + K["skew"] * my + K["cx"]
    ui, vi = np.rint(u).astype(np.int64), np.rint(v).astype(np.int64)
    depth = np.full((height, width), np.inf, dtype=np.float32)
    zf = z.astype(np.float32)
    for dv in range(-splat, splat + 1):
        for du in range(-splat, splat + 1):
            uu, vv = ui + du, vi + dv
            ins = (uu >= 0) & (uu < width) & (vv >= 0) & (vv < height)
            np.minimum.at(depth, (vv[ins], uu[ins]), zf[ins])
    depth[~np.isfinite(depth)] = np.nan
    return depth
