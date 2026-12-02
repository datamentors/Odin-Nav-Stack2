#!/usr/bin/env python3
"""OpenCLIP ViT-B/32 (LAION-2B) for the GPU detector service: one 512-d appearance embedding per object (its box crop)
and the same embedding for a text, so objects can be found by a description ("a red chair"). Both are L2-normalised:
their dot product is the cosine similarity. Model file: ~/odin_test/models/open_clip_vit_b_32_laion2b.bin.
"""
import os

import numpy as np

from models.detectors import MODELS

WEIGHTS = os.path.join(MODELS, "open_clip_vit_b_32_laion2b.bin")
PAD = 0.1   # crop margin around the box (share of its size): a little context helps CLIP


class Embedder:
    def __init__(self):
        import open_clip
        import torch
        self.torch = torch
        self.dev = "cuda" if torch.cuda.is_available() else "cpu"
        model, _, self.preprocess = open_clip.create_model_and_transforms("ViT-B-32", pretrained=WEIGHTS, device=self.dev)
        self.model = model.eval().half() if self.dev == "cuda" else model.eval()
        self.tokenizer = open_clip.get_tokenizer("ViT-B-32")
        self.dim = 512

    def _norm(self, x):
        x = x.float()
        return (x / x.norm(dim=-1, keepdim=True)).cpu().numpy().astype(np.float32)

    def images(self, img, boxes):
        """BGR image + N boxes (x1, y1, x2, y2, its pixels) -> N x 512 float32."""
        from PIL import Image
        if len(boxes) == 0:
            return np.zeros((0, self.dim), np.float32)
        h, w = img.shape[:2]
        crops = []
        for x1, y1, x2, y2 in np.asarray(boxes, np.float32):
            px, py = PAD * (x2 - x1), PAD * (y2 - y1)
            xa, ya = int(max(0, x1 - px)), int(max(0, y1 - py))
            xb, yb = int(min(w, x2 + px)), int(min(h, y2 + py))
            crop = img[ya:max(yb, ya + 1), xa:max(xb, xa + 1), ::-1]   # BGR -> RGB
            crops.append(self.preprocess(Image.fromarray(np.ascontiguousarray(crop))))
        x = self.torch.stack(crops).to(self.dev)
        with self.torch.no_grad():
            return self._norm(self.model.encode_image(x.half() if self.dev == "cuda" else x))

    def text(self, text):
        """A description -> 512 float32, embedded as "a photo of <text>" (CLIP's usual prompt: closer to the crops)."""
        with self.torch.no_grad():
            return self._norm(self.model.encode_text(self.tokenizer(["a photo of " + text]).to(self.dev)))[0]
