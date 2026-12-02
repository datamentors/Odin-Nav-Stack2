"""The top-view image: an image of bounded size, with or without an occupancy grid."""
import numpy as np

from perception_core import debug_bev_image as bev_image

OBJS = [{"id": 1, "label": "chair", "position": [2.0, 1.0, 0.4], "size": [0.5, 0.9, 0.4], "observations": 4, "last_seen": 1.0},
        {"id": 2, "label": "person", "position": [-1.0, 3.0, 0.9], "size": None, "observations": 3, "last_seen": 2.0}]


def test_without_a_map_draws_objects_and_robot():
    img = bev_image.render(OBJS, robot=(0.0, 0.0, 0.5), max_px=600)
    assert img.ndim == 3 and img.shape[2] == 3 and max(img.shape[:2]) <= 600
    assert (img != 255).any()


def test_on_an_occupancy_grid_the_walls_show():
    data = np.zeros((40, 60), np.int8)
    data[:, 0] = 100                      # a wall along x = origin
    grid = {"data": data, "resolution": 0.1, "origin": (-1.0, -1.0)}
    img = bev_image.render(OBJS, grid=grid, robot=(0.0, 0.0, 0.0))
    assert tuple(img[img.shape[0] // 2, 0]) == bev_image.OCCUPIED
    assert abs(img.shape[1] / img.shape[0] - 60 / 40) < 0.05   # the map's aspect ratio
