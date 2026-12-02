"""Box -> 3D point from the lidar depth image, and camera point -> map."""
import numpy as np

from perception_core import geometry as G

K = {"fx": 700.0, "fy": 700.0, "cx": 800.0, "cy": 648.0, "skew": 0.0}


def test_the_near_surface_counts_not_what_is_seen_through_the_object():
    depth = np.full((1296, 1600), 6.0, np.float32)      # the wall behind
    depth[400:900:2, 600:1000:2] = 2.0                  # the chair: sparse lidar points on it
    assert abs(G.box_to_3d(K, depth, (600, 400, 1000, 900))[2] - 2.0) < 0.05


def test_box_centre_on_the_optical_axis_is_straight_ahead():
    depth = np.full((1296, 1600), 3.0, np.float32)
    x, y, z = G.box_to_3d(K, depth, (700, 548, 900, 748))
    assert abs(x) < 1e-6 and abs(y) < 1e-6 and abs(z - 3.0) < 1e-6


def test_millimetre_depth_images_give_metres():
    depth = np.full((100, 100), 2500, np.uint16)
    assert abs(G.box_depth(depth, (10, 10, 90, 90), units=G.units_of("16UC1")) - 2.5) < 1e-6


def test_no_lidar_points_no_position_but_small_far_boxes_need_fewer_points():
    depth = np.zeros((1296, 1600), np.float32)
    assert G.box_to_3d(K, depth, (600, 400, 1000, 900)) is None
    depth[105:115:2, 105:115:2] = 9.0                   # 25 points on a 20 x 20 px box (a far object)
    assert abs(G.box_depth(depth, (100, 100, 120, 120)) - 9.0) < 1e-6


def test_reads_the_odin1_calibration(tmp_path):
    f = tmp_path / "calib.yaml"
    f.write_text("cam_0:\n  A11: 735.78\n  A12: 0.5\n  A22: 736.22\n  u0: 786.05\n  v0: 657.58\n")
    k = G.load_intrinsics(str(f))
    assert (k["fx"], k["fy"], k["cx"], k["cy"]) == (735.78, 736.22, 786.05, 657.58)


def test_camera_forward_is_map_forward_with_the_optical_rotation():
    q = (-0.5, 0.5, -0.5, 0.5)                          # camera optical frame (z forward) in a robot frame (x forward)
    x, y, z = G.point_to_map((1.0, 2.0, 0.5), q, 0.0, -0.3, 2.0)   # 2 m ahead, 0.3 m up
    assert abs(x - 3.0) < 1e-9 and abs(y - 2.0) < 1e-9 and abs(z - 0.8) < 1e-9
    assert abs(G.yaw_of_quat(0, 0, np.sin(0.5), np.cos(0.5)) - 1.0) < 1e-9


def test_size_has_the_box_width_height_and_a_depth_from_the_points_behind_the_front():
    depth = np.full((1296, 1600), 9.0, np.float32)                 # the wall far behind
    depth[400:900, 600:800] = 2.0                                   # front half of an object 2.0-2.4 m away
    depth[400:900, 800:1000] = 2.2
    (x, y, z), (w, h, d), n = G.box_3d(K, depth, (600, 400, 1000, 900))
    assert n > 1000                                                  # the lidar points used
    assert abs(z - 2.0) < 1e-6
    assert abs(w - 400 * 2.0 / 700) < 1e-6 and abs(h - 500 * 2.0 / 700) < 1e-6
    assert abs(d - 0.4) < 0.02                                       # twice the 0.2 m seen behind the front; not the wall


def test_pose_matrix_and_point_to_map_agree():
    t, r = (1.0, 2.0, 0.5), (-0.5, 0.5, -0.5, 0.5)
    p = G.pose_matrix(t, r) @ [0.0, -0.3, 2.0, 1.0]
    assert np.allclose(p[:3], G.point_to_map(t, r, 0.0, -0.3, 2.0), atol=1e-9)


def test_sparse_lidar_depth_keeps_the_nearest_return_of_each_block():
    d = np.zeros((4, 4), np.float32)
    d[0, 0], d[1, 1], d[3, 3], d[2, 0] = 3.0, 2.0, np.inf, 30.0   # 30 m: past the range limit
    r = G.reduce_depth(d, 2, max_depth=8.0)
    assert r[0, 0] == 2.0 and np.isnan(r[0, 1]) and np.isnan(r[1, 0]) and np.isnan(r[1, 1])


def test_halving_an_image_halves_its_focal_length_and_keeps_pixel_centres():
    k = G.scale_intrinsics({"fx": 100.0, "fy": 80.0, "cx": 9.5, "cy": 4.5, "skew": 0.0}, 0.5, 0.5)
    assert (k["fx"], k["fy"], k["cx"], k["cy"]) == (50.0, 40.0, 4.5, 2.0)
