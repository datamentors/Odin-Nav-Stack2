"""Dense open-vocabulary map of the Odin1 views with RayFronts (go2_agx/third_party/RayFronts, a git submodule).

Every voxel holds the RADIO feature of what the camera saw there (RayFronts' NARADIO encoder), fused over the frames
by RayFronts' SemanticVoxelMap. A text is put in the same language space (SigLIP), so the map is queried by text ("a
suitcase", "the sofa", "a wooden floor") without a detector or a class list. This module only adapts our data to it:
the Odin1 camera image, the lidar depth image of pcd2depth (same pixels) and the map <- camera optical pose (TF) ->
process_posed_rgbd; a text -> a relevancy per voxel and a goal.

Relevancy (as LERF and RayFronts' prompts): the softmax of the query against a few generic labels (NEGATIVES), so a
voxel scores high only where the text fits better than "wall", "floor"... SigLIP's raw cosine is small and varies per
text: it cannot be thresholded.

Sizes: the encoder sees the image at ENCODER_SIZE; the depth image is reduced DEPTH_STRIDE times (the nearest valid
lidar depth per block: the lidar is sparse; returns past MAX_DEPTH dropped) and the features are spread over it.
Memory: the encoder gives language-aligned (SigLIP) features, which a voxel keeps reduced to FEAT_DIM by RayFronts'
PCA compressor (fitted on the first frame); a text is reduced by the same PCA and compared there.
"""
import os

from detectors import MODELS

# The encoder's weights (RADIO from torch hub, the SigLIP text tower from Hugging Face) are read from here, offline:
# setup_models.py puts them there. Set before torch / huggingface_hub are imported (they read it once).
DENSE_MAP_CACHE = os.path.join(MODELS, "dense_map")
os.environ["TORCH_HOME"] = os.path.join(DENSE_MAP_CACHE, "torch")
os.environ["HF_HOME"] = os.path.join(DENSE_MAP_CACHE, "huggingface")
os.environ.setdefault("HF_HUB_OFFLINE", "1")

import numpy as np  # noqa: E402
import torch  # noqa: E402
from rayfronts.image_encoders import NARadioEncoder  # noqa: E402
from rayfronts.feat_compressors import PcaCompressor  # noqa: E402
from rayfronts.mapping import SemanticVoxelMap  # noqa: E402
from rayfronts.utils import compute_cos_sim  # noqa: E402

ENCODER_SIZE = (512, 640)   # (h, w) given to RADIO: multiples of its 16 px patch, ~ the Odin1's 1296 x 1600
DEPTH_STRIDE = 4            # 1296 x 1600 depth -> 324 x 400
MAX_DEPTH = 8.0             # m: farther lidar returns are sparse and their pixels' features coarse
FEAT_DIM = 128              # stored feature size (SigLIP: 1152)
NEGATIVES = ("object", "things", "stuff", "texture", "wall", "floor", "ceiling")
MIN_RELEVANCY = 0.5         # a voxel is the query's when the text beats all the generic labels


def pose_matrix(t, q):
    """(tx, ty, tz), (qx, qy, qz, qw) -> 4 x 4 transform."""
    x, y, z, w = q
    m = np.eye(4)
    m[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    m[:3, 3] = t
    return m


def reduce_depth(depth, stride, max_depth=MAX_DEPTH):
    """H x W depth (m; 0, NaN, inf = none) -> (H / stride) x (W / stride): the nearest valid depth of each block
    (NaN = none), depths past max_depth dropped."""
    d = torch.as_tensor(depth, dtype=torch.float32)
    d = torch.where(torch.isfinite(d) & (d > 0) & (d <= max_depth), d, torch.full_like(d, float("inf")))
    d = -torch.nn.functional.max_pool2d(-d[None, None], stride)[0, 0]
    return torch.where(torch.isfinite(d), d, torch.full_like(d, float("nan")))


def scale_intrinsics(K, sx, sy):
    """Our intrinsics (geometry.load_intrinsics) -> 3 x 3 of the image scaled by (sx, sy), pixel centres kept."""
    return torch.tensor([[K["fx"] * sx, K["skew"] * sx, (K["cx"] + 0.5) * sx - 0.5],
                         [0.0, K["fy"] * sy, (K["cy"] + 0.5) * sy - 0.5],
                         [0.0, 0.0, 1.0]], dtype=torch.float32)


def load_encoder(device):
    """NARADIO: RADIO v2.5-B (non-commercial license, see setup_models.py) + its SigLIP language adaptor."""
    return NARadioEncoder(device=device, model_version="radio_v2.5-b", lang_model="siglip",
                          input_resolution=list(ENCODER_SIZE), return_radio_features=False, compile=False)


class DenseMap:
    def __init__(self, K, image_size, vox_size=0.1, max_pts_per_frame=20000, encoder=None, feat_dim=FEAT_DIM,
                 device=None):
        """K: the Odin1 intrinsics (geometry.load_intrinsics); image_size: (h, w) of the camera image. encoder: a
        RayFronts language-aligned spatial encoder (default: NARADIO, RADIO v2.5-B + SigLIP, from torch hub).
        feat_dim: stored feature size (PCA), None = the encoder's."""
        self.device = device or ("cuda" if torch.cuda.is_available() else "cpu")
        h, w = image_size
        self.encoder = encoder or load_encoder(self.device)
        dh, dw = h // DEPTH_STRIDE, w // DEPTH_STRIDE
        self.vox_size, self._negatives = vox_size, None
        self.map = SemanticVoxelMap(scale_intrinsics(K, dw / w, dh / h).to(self.device), device=self.device,
                                    encoder=self.encoder, vox_size=vox_size,
                                    feat_compressor=PcaCompressor(feat_dim) if feat_dim else None,
                                    max_pts_per_frame=max_pts_per_frame,
                                    vox_accum_period=1)

    def add_frame(self, bgr, depth, pose):
        """bgr: H x W x 3 uint8 camera image; depth: H x W metres (same pixels); pose: 4 x 4 map <- camera optical."""
        rgb = torch.from_numpy(np.ascontiguousarray(bgr[..., ::-1])).to(self.device).permute(2, 0, 1)[None].float() / 255
        rgb = torch.nn.functional.interpolate(rgb, size=ENCODER_SIZE, mode="bilinear", antialias=True)
        d = reduce_depth(depth, DEPTH_STRIDE).to(self.device)[None, None]
        with torch.no_grad():
            self.map.process_posed_rgbd(rgb, d, torch.as_tensor(pose, dtype=torch.float32, device=self.device)[None])

    def voxels(self):
        """(N x 3 voxel centres, N x 3 colours 0-1) in the map frame."""
        return self.map.global_vox_xyz.cpu().numpy(), self.map.global_vox_rgb.cpu().numpy()

    def text_features(self, text):
        """[text] + NEGATIVES -> their features in the stored feature space (PCA-reduced when the map is), the query
        of relevancy() and SemanticGrid.relevancy(). The generic labels are encoded once."""
        with torch.no_grad():
            if self._negatives is None:
                self._negatives = self._to_stored(self.encoder.encode_labels(list(NEGATIVES)))
            return torch.cat([self._to_stored(self.encoder.encode_labels([text])), self._negatives])

    def _to_stored(self, f):
        comp = self.map.feat_compressor
        return comp.compress(f) if comp is not None else f

    def _voxel_feats(self, a, b):
        """Stored features of voxels a..b, language-aligned (a no-op for the default encoder)."""
        f = self.map.global_vox_feat[a:b]
        if self.map.feat_compressor is None:
            f = self.encoder.align_spatial_features_with_language(f[..., None, None])[..., 0, 0]
        return f

    def relevancy(self, text, chunk=50000):
        """A text -> N relevancies of the voxels (aligned with voxels()), in [0, 1]. As the map's text_query, but
        over chunks of voxels: compute_cos_sim broadcasts labels x voxels x features at once (GBs for 10^6 voxels)."""
        q = self.text_features(text)
        with torch.no_grad():
            n = self.map.global_vox_feat.shape[0]
            out = [compute_cos_sim(q, self._voxel_feats(a, a + chunk), softmax=True)[:, 0] for a in range(0, n, chunk)]
        return torch.cat(out).cpu().numpy()

    def to_grid(self, grid):
        """Fills a SemanticGrid (the /map cells) with the voxels: features, weights = their observation counts."""
        with torch.no_grad():
            feats = self._voxel_feats(0, None).half().cpu().numpy()
        grid.fill(self.map.global_vox_xyz.cpu().numpy(), feats, self.map.global_vox_conf[:, 0].cpu().numpy(),
                  self.vox_size)
        return grid

    def goal(self, text, radius=0.75):
        """Where text is: the centroid of the relevant voxels within radius m of the most relevant one, weighted by
        relevancy -> ((x, y, z), best relevancy), or None when no voxel reaches MIN_RELEVANCY."""
        r = self.relevancy(text)
        if r.size == 0 or r.max() < MIN_RELEVANCY:
            return None
        xyz = self.voxels()[0]
        near = (np.linalg.norm(xyz - xyz[int(r.argmax())], axis=1) <= radius) & (r >= MIN_RELEVANCY)
        return tuple(float(v) for v in np.average(xyz[near], axis=0, weights=r[near])), float(r.max())

    def save(self, path):
        self.map.save(path)

    def load(self, path):
        self.map.load(path)
