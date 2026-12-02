"""The dense map end to end with a fake encoder (feature = pixel colour, a label's text feature = its colour), queried
through the semantic grid as the service does: no model download."""
import numpy as np
import torch

from models.dense_encoder import NEGATIVES, DenseMap
from perception_core.geometry import pose_matrix
from perception_core.semantic_grid import SemanticGrid

COLOURS = {"red": (1.0, 0.0, 0.0), "green": (0.0, 1.0, 0.0), "blue": (0.0, 0.0, 1.0)}
K = {"fx": 25.0, "fy": 25.0, "cx": 19.5, "cy": 15.5, "skew": 0.0}   # of the 40 x 32 depth image


class ColourEncoder:
    def encode_image_to_feat_map(self, rgb):
        return rgb

    def align_spatial_features_with_language(self, f):
        return f

    def encode_labels(self, labels):
        grey = (0.4, 0.4, 0.4)   # the generic labels fit every colour a little
        return torch.tensor([COLOURS.get(t, grey) if t not in NEGATIVES else grey for t in labels])


def mapped():
    """A camera at the map origin (optical frame = map frame) sees a wall 2 m ahead: left half red, right half green."""
    bgr = np.zeros((128, 160, 3), np.uint8)
    bgr[:, :80, 2] = 255
    bgr[:, 80:, 1] = 255
    dm = DenseMap(K, vox_size=0.1, encoder=ColourEncoder(), feat_dim=None, device="cpu")
    dm.add_frame(bgr, np.full((32, 40), 2.0, np.float32), pose_matrix((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)))
    return dm, dm.to_grid(SemanticGrid((-2.0, -2.0), 0.05, 80, 80, z_min=0.0, z_bin=0.2, z_bins=20))   # wall: z = 2 m


def goal(dm, g, text):
    return g.goal(g.relevancy_map(g.relevancy(dm.text_features(text))))


def test_a_text_is_found_where_the_camera_saw_it_in_the_map_cells():
    dm, g = mapped()
    (x, _), best = goal(dm, g, "red")
    assert x < 0 and best > 0.9                     # the red half, left of the camera
    assert goal(dm, g, "green")[0][0] > 0
    assert goal(dm, g, "blue") is None              # nothing blue was seen
