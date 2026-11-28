"""Box <-> bearing math, goals and frames (same numbers as the ROS 1 nodes)."""
import math

import numpy as np

from go2_agx_ros2.logic import geometry as G


def test_point_to_map_identity_and_yaw():
    assert G.point_to_map_xy((1, 2, 0), (0, 0, 0, 1), 3, 4, 5) == (4, 6)
    qz, qw = G.yaw_to_quat_zw(math.pi / 2)
    x, y = G.point_to_map_xy((10, 20, 0), (0, 0, qz, qw), 1.0, 0.0, 0.0)
    assert abs(x - 10) < 1e-9 and abs(y - 21) < 1e-9


def _unit(q):
    n = math.sqrt(sum(c * c for c in q))
    return tuple(c / n for c in q)


def test_driver_camera_link_is_optical():
    # real Go2 TF lidar_link -> camera_link (recon tf.jsonl): optical z = forward, optical x = right (-y)
    q = _unit((-0.5063, 0.4978, -0.4978, 0.5063))
    x, y = G.point_to_map_xy((0, 0, 0), q, 0.0, 0.0, 2.0)
    assert abs(x - 2.0) < 0.02 and abs(y) < 0.05
    x, y = G.point_to_map_xy((0, 0, 0), q, 1.0, 0.0, 0.0)
    assert abs(x) < 0.02 and abs(y + 1.0) < 0.02


def test_ons2_odin1_camera_link_is_not_optical():
    # ONS2 static odin1_lidar_link -> odin1_camera_link (ROS 1 and ROS 2 bringup): the inverse rotation.
    # A detection 2 m ahead would land 2 m to the RIGHT: never use this frame for the detections.
    q = _unit((0.497, -0.499, 0.499, 0.504))
    x, y = G.point_to_map_xy((0, 0, 0), q, 0.0, 0.0, 2.0)
    assert abs(x) < 0.05 and abs(y + 2.0) < 0.02


def test_camera_side_texts():
    d, a = G.camera_dist_angle(0.4546658952238137, 2.2114620208740234)   # fixture chair
    assert round(d, 2) == 2.26 and G.camera_side(a) == "11 deg right"
    assert G.camera_side(9.9) == "ahead" and G.camera_side(-30.5) == "30 deg left"


def test_map_relative_side_and_bearing():
    d, s = G.map_relative_side(1.0, 1.0, 0.0, 0.0, 0.0)
    assert round(d, 3) == round(math.sqrt(2), 3) and s == "45 deg left"
    assert G.map_relative_side(-2.0, 0.0, 0.0, 0.0, 0.0)[1] == "behind"
    assert round(G.bearing_deg(0.0, -1.0, 0.0, 0.0, 0.0)) == -90


def test_goal_in_front_and_candidates():
    gx, gy, yaw, L = G.goal_in_front(5.0, 0.0, 0.0, 0.0, 0.8)
    assert (round(gx, 3), round(gy, 3), round(yaw, 3), L) == (4.2, 0.0, 0.0, 5.0)
    c = list(G.goal_candidates(5.0, 0.0, 0.0, 0.0, 0.8))
    assert len(c) == 25
    assert (round(c[0][0], 3), round(c[0][1], 3)) == (4.2, 0.0) and c[0][3:] == (0.8, 0)
    gx, gy, yaw, d, da = c[1]
    assert da == 30 and abs(math.hypot(gx - 5.0, gy) - 0.8) < 1e-9
    assert abs(math.atan2(0.0 - gy, 5.0 - gx) - yaw) < 1e-9     # always facing the object
    assert G.candidate_text(1.1, -30) == "1.1 m from it, 30 deg to the side"
    assert G.candidate_text(0.8, 0) == "0.8 m from it"


def test_motion_since():
    fwd, side, dyaw = G.motion_since((0, 0, math.pi / 2), 0.0, 0.1, math.pi / 2)
    assert abs(fwd - 0.1) < 1e-9 and abs(side) < 1e-9 and abs(dyaw) < 1e-9


def test_calib_and_unproject():
    txt = "  A11: 731.18\n  A12: -0.3172\n  A22: 731.04\n  u0: 817.9\n  v0: 674.16\n"
    K = G.parse_calib(txt)
    assert K == {"fx": 731.18, "fy": 731.04, "cx": 817.9, "cy": 674.16, "skew": -0.3172}
    x, y, z = G.unproject_pinhole(K["cx"], K["cy"], 2.0, K)
    assert (x, y, z) == (0.0, 0.0, 2.0)
    x, y, z = G.unproject_pinhole(K["cx"] + K["fx"], K["cy"], 2.0, K)
    assert abs(x - 2.0) < 1e-9 and z == 2.0


def test_object_depth_percentile_ignores_background():
    depth = np.full((100, 100), 7.9, np.float32)          # wall behind a hollow chair
    depth[20:80, 20:30] = 1.5                             # chair leg on the left of the box
    depth[20:80, 70:80] = 1.5
    d = G.object_depth(depth, 10, 10, 90, 90, 50, 50, 20.0)
    assert d == 1.5
    assert G.depth_center_median(depth, 50, 50) == np.float32(7.9)
    tiny = np.full((100, 100), np.nan, np.float32)
    tiny[48:53, 48:53] = 3.0
    assert G.object_depth(tiny, 48, 48, 52, 52, 50, 50) == 3.0   # too few points in the box -> centre median


def test_letterbox_and_scale_boxes_roundtrip():
    img = np.zeros((1296, 1600, 3), np.uint8)
    lb, ratio, (dw, dh) = G.letterbox(img, 640, stride=32, auto=True)
    assert lb.shape == (544, 640, 3)                      # 1600x1296 -> 640x518 + pad to stride 32
    r = ratio[0]
    box = [400, 300, 800, 900]
    lbb = [box[0] * r + dw, box[1] * r + dh, box[2] * r + dw, box[3] * r + dh]
    back = G.scale_boxes(lb.shape[:2], [lbb], img.shape)[0]
    assert all(abs(a - b) <= 1 for a, b in zip(back, box))
    assert G.scale_boxes((544, 640), [[-10, -10, 9999, 9999]], img.shape)[0] == [0.0, 0.0, 1600.0, 1296.0]


def test_box_to_camera_fixture_like():
    K = dict(G.DEFAULT_K)
    depth = np.full((1296, 1600), 2.2, np.float32)
    X, Y, Z, d = G.box_to_camera(826, 569, 1071, 875, depth, K, 1600, 1296)
    assert Z == np.float32(2.2) and X > 0.3 and d == np.float32(2.2)
    assert G.box_to_camera(0, 0, 10, 10, np.zeros((1296, 1600), np.float32), K, 1600, 1296) is None
