"""Raw lidar cloud -> depth image in the camera's pixels (pure logic)."""
import numpy as np

from go2_agx_ros2.logic.lidar_depth import parse_tcl, project_cloud

K = {"fx": 700.0, "fy": 700.0, "cx": 800.0, "cy": 650.0, "skew": 0.0}
TXT = """Tcl_0: [
  -0.01816, -0.99982, -0.00504, 0.04141,
  0.00086, 0.00503, -0.99999, -0.01231,
  0.99983, -0.01817, 0.00077, -0.00526,
  0.00000, 0.00000, 0.00000, 1.00000
]
cam_0:
"""
# lidar x forward, y left, z up  ->  optical z forward, x right, y down
TCL = np.array([[0, -1, 0, 0], [0, 0, -1, 0], [1, 0, 0, 0], [0, 0, 0, 1]], dtype=float)


def test_parse_tcl_reads_the_calibration_matrix():
    t = parse_tcl(TXT)
    assert t.shape == (4, 4) and abs(t[0, 1] + 0.99982) < 1e-9 and abs(t[3, 3] - 1) < 1e-12


def test_a_point_ahead_lands_on_the_principal_point_with_its_range_as_depth():
    d = project_cloud([[3.0, 0.0, 0.0]], TCL, K, 1600, 1296, splat=0)
    assert abs(d[650, 800] - 3.0) < 1e-5
    assert np.isnan(d[0, 0]) and np.count_nonzero(~np.isnan(d)) == 1


def test_left_and_up_move_to_the_left_and_up_in_the_image():
    d = project_cloud([[2.0, 0.2, 0.0], [2.0, 0.0, 0.3]], TCL, K, 1600, 1296, splat=0)
    assert abs(d[650, int(round(800 - 700 * 0.1))] - 2.0) < 1e-5     # y left -> u smaller
    assert abs(d[int(round(650 - 700 * 0.15)), 800] - 2.0) < 1e-5    # z up -> v smaller


def test_nearest_point_wins_behind_points_and_out_of_view_are_dropped_and_splat_fills_a_block():
    pts = [[5.0, 0.0, 0.0], [2.0, 0.0, 0.0], [-1.0, 0.0, 0.0], [0.05, 0.0, 0.0], [1.0, 9.0, 0.0], [np.nan, 0, 0]]
    d = project_cloud(pts, TCL, K, 1600, 1296, splat=1)
    assert abs(d[650, 800] - 2.0) < 1e-5            # 5 m behind the 2 m one; the -1 m and 0.05 m points are dropped
    assert np.count_nonzero(~np.isnan(d)) == 9       # one point, 3x3 block (the 9 m left one is out of the image)
