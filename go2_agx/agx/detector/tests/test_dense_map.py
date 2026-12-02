"""DenseMap with a fake encoder (feature = pixel colour, a label's text feature = its colour): no model download."""
import numpy as np
import torch

from dense_map import NEGATIVES, DenseMap, pose_matrix, reduce_depth

COLOURS = {"red": (1.0, 0.0, 0.0), "green": (0.0, 1.0, 0.0), "blue": (0.0, 0.0, 1.0)}
K = {"fx": 100.0, "fy": 100.0, "cx": 79.5, "cy": 63.5, "skew": 0.0}


class ColourEncoder:
    def encode_image_to_feat_map(self, rgb):
        return rgb

    def align_spatial_features_with_language(self, f):
        return f

    def encode_labels(self, labels):
        grey = (0.4, 0.4, 0.4)   # the generic labels fit every colour a little
        return torch.tensor([COLOURS.get(t, grey) if t not in NEGATIVES else grey for t in labels])


def scene():
    """160 x 128 image, left half red, right half green, a wall 2 m ahead."""
    bgr = np.zeros((128, 160, 3), np.uint8)
    bgr[:, :80, 2] = 255
    bgr[:, 80:, 1] = 255
    return bgr, np.full((128, 160), 2.0, np.float32)


def test_a_text_is_found_where_the_camera_saw_it_in_the_map_frame():
    dm = DenseMap(K, (128, 160), vox_size=0.1, encoder=ColourEncoder(), feat_dim=None, device="cpu")
    pose = pose_matrix((5.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))   # camera 5 m along map x, looking along map z
    bgr, depth = scene()
    dm.add_frame(bgr, depth, pose)
    (x, y, z), best = dm.goal("red")
    assert best > 0.9 and x < 5.0 and abs(z - 2.0) < 0.15     # left of the camera, on the wall
    assert dm.goal("green")[0][0] > 5.0
    assert dm.goal("blue") is None                             # nothing blue was seen


def test_sparse_lidar_depth_keeps_the_nearest_return_of_each_block():
    d = np.zeros((4, 4), np.float32)
    d[0, 0], d[1, 1], d[3, 3] = 3.0, 2.0, np.inf
    r = reduce_depth(d, 2)
    assert r[0, 0] == 2.0 and torch.isnan(r[1, 1]) and torch.isnan(r[0, 1])


def test_the_map_queried_in_the_occupancy_grid_cells():
    from perception_core.semantic_grid import SemanticGrid
    dm = DenseMap(K, (128, 160), vox_size=0.1, encoder=ColourEncoder(), feat_dim=None, device="cpu")
    bgr, depth = scene()
    dm.add_frame(bgr, depth, pose_matrix((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)))
    g = dm.to_grid(SemanticGrid((-2.0, -2.0), 0.05, 80, 80, z_min=0.0, z_bin=0.2, z_bins=20))   # the wall: z = 2 m
    (x, _), best = g.goal(g.relevancy_map(g.relevancy(dm.text_features("red").numpy())))
    assert x < 0 and best > 0.9                                # the red half, left of the camera


def test_lidar_returns_past_the_range_limit_are_dropped():
    assert torch.isnan(reduce_depth(np.full((2, 2), 30.0, np.float32), 2, max_depth=8.0)[0, 0])
