"""The dense (embedding) semantic map's model side: RayFronts (go2_agx/third_party/RayFronts, a git submodule).

Every voxel holds the language-aligned feature of what the camera saw there (RayFronts' NARADIO encoder: RADIO +
SigLIP), fused over the keyframes by RayFronts' SemanticVoxelMap, so the map is queried by any text ("a suitcase",
"a wooden floor") without a detector or a class list. This module only adapts our keyframes to it (the image at
semantic_grid.ENCODER_SIZE, the lidar depth already reduced by geometry.reduce_depth, the map <- camera optical pose)
and gives the features of a text, and of the voxels for perception_core.semantic_grid, which answers the queries.

A text is compared with a few generic labels (NEGATIVES, as LERF and RayFronts' prompts): SigLIP's raw cosine is small
and varies per text, it cannot be thresholded. Memory: a voxel keeps its feature reduced to FEAT_DIM by RayFronts' PCA
compressor (fitted on the first keyframe); a text is reduced by the same PCA.
"""
import os

from models.detectors import MODELS

# The encoder's weights (RADIO from torch hub, the SigLIP text tower from Hugging Face) are read from here, offline:
# setup_models.py puts them there. Set before torch / huggingface_hub are imported (they read it once).
DENSE_MAP_CACHE = os.path.join(MODELS, "dense_map")
os.environ["TORCH_HOME"] = os.path.join(DENSE_MAP_CACHE, "torch")
os.environ["HF_HOME"] = os.path.join(DENSE_MAP_CACHE, "huggingface")
os.environ.setdefault("HF_HUB_OFFLINE", "1")

import numpy as np  # noqa: E402
import torch  # noqa: E402
from rayfronts.feat_compressors import PcaCompressor  # noqa: E402
from rayfronts.image_encoders import NARadioEncoder  # noqa: E402
from rayfronts.mapping import SemanticVoxelMap  # noqa: E402

from perception_core.semantic_grid import ENCODER_SIZE  # noqa: E402

FEAT_DIM = 128              # stored feature size (SigLIP: 1152)
NEGATIVES = ("object", "things", "stuff", "texture", "wall", "floor", "ceiling")


def load_encoder(device):
    """NARADIO: RADIO v2.5-B (non-commercial license, see setup_models.py) + its SigLIP language adaptor."""
    return NARadioEncoder(device=device, model_version="radio_v2.5-b", lang_model="siglip",
                          input_resolution=list(ENCODER_SIZE), return_radio_features=False, compile=False)


class DenseMap:
    def __init__(self, K, vox_size=0.1, max_pts_per_frame=20000, encoder=None, feat_dim=FEAT_DIM, device=None):
        """K: intrinsics (geometry.load_intrinsics) of the depth images it will get. encoder: a RayFronts
        language-aligned spatial encoder (default: load_encoder). feat_dim: stored feature size (PCA), None = the
        encoder's."""
        self.device = device or ("cuda" if torch.cuda.is_available() else "cpu")
        self.encoder = encoder or load_encoder(self.device)
        self.vox_size, self._negatives = vox_size, None
        Kt = torch.tensor([[K["fx"], K["skew"], K["cx"]], [0.0, K["fy"], K["cy"]], [0.0, 0.0, 1.0]], dtype=torch.float32)
        self.map = SemanticVoxelMap(Kt.to(self.device), device=self.device, encoder=self.encoder, vox_size=vox_size,
                                    feat_compressor=PcaCompressor(feat_dim) if feat_dim else None,
                                    max_pts_per_frame=max_pts_per_frame, vox_accum_period=1)

    def voxel_count(self):
        return 0 if self.map.is_empty() else int(self.map.global_vox_xyz.shape[0])

    def add_frame(self, bgr, depth, pose):
        """bgr: camera image (uint8, any size: resized to ENCODER_SIZE); depth: metres, NaN = none, the size K is for;
        pose: 4 x 4 map <- camera optical frame."""
        rgb = torch.from_numpy(np.ascontiguousarray(bgr[..., ::-1])).to(self.device).permute(2, 0, 1)[None].float() / 255
        if tuple(rgb.shape[-2:]) != ENCODER_SIZE:
            rgb = torch.nn.functional.interpolate(rgb, size=ENCODER_SIZE, mode="bilinear", antialias=True)
        d = torch.from_numpy(np.asarray(depth, np.float32)).to(self.device)[None, None]
        with torch.no_grad():
            self.map.process_posed_rgbd(rgb, d, torch.as_tensor(pose, dtype=torch.float32, device=self.device)[None])

    def text_features(self, text):
        """[text] + NEGATIVES -> their features in the stored feature space (PCA-reduced when the map is), the query
        of SemanticGrid.relevancy(). The generic labels are encoded once."""
        with torch.no_grad():
            if self._negatives is None:
                self._negatives = self._to_stored(self.encoder.encode_labels(list(NEGATIVES)))
            return torch.cat([self._to_stored(self.encoder.encode_labels([text])), self._negatives]).cpu().numpy()

    def _to_stored(self, f):
        comp = self.map.feat_compressor
        return comp.compress(f) if comp is not None else f

    def to_grid(self, grid):
        """Fills a SemanticGrid (the /map cells) with the voxels: language-aligned features (a no-op alignment for the
        default encoder), weights = their observation counts."""
        with torch.no_grad():
            f = self.map.global_vox_feat
            if self.map.feat_compressor is None:
                f = self.encoder.align_spatial_features_with_language(f[..., None, None])[..., 0, 0]
            grid.fill(self.map.global_vox_xyz.cpu().numpy(), f.half().cpu().numpy(),
                      self.map.global_vox_conf[:, 0].cpu().numpy(), self.vox_size)
        return grid

    def heights(self):
        """The voxels' z (map frame), for the floor estimate."""
        return self.map.global_vox_xyz[:, 2].cpu().numpy()

    def save(self, path):
        """To path (RayFronts' .pt), written to a temporary file first: a crash never leaves half a map."""
        self.map.save(path + ".tmp")
        os.replace(path + ".tmp", path)
