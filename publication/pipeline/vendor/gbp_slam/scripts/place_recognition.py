"""Lightweight visual place recognition for inter-robot loop closure.

Uses a pre-trained ResNet18 backbone with Generalised Mean (GeM) pooling to
produce compact L2-normalised descriptors for each keyframe.  Cosine similarity
between cross-robot descriptor pairs replaces the naive distance-based spatial
pre-filter, so only genuinely similar-looking keyframes become ICP candidates.

Architecture mirrors the CosPlace ResNet18/64 design used by Swarm-SLAM:
    RGB image → ResNet18 (ImageNet weights, layer4 output) → GeM pool → L2-norm
"""

import numpy as np
import torch
import torch.nn as nn
import torchvision.models as models
import torchvision.transforms as T
from PIL import Image


# ---------------------------------------------------------------------------
# GeM pooling layer
# ---------------------------------------------------------------------------

class GeM(nn.Module):
    """Generalised Mean pooling (better than global average for place recog)."""
    def __init__(self, p: float = 3.0, eps: float = 1e-6):
        super().__init__()
        self.p = nn.Parameter(torch.ones(1) * p)
        self.eps = eps

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return x.clamp(min=self.eps).pow(self.p).mean(dim=(-2, -1)).pow(1.0 / self.p)


# ---------------------------------------------------------------------------
# Descriptor encoder
# ---------------------------------------------------------------------------

class PlaceEncoder:
    """Encodes RGB images as compact L2-normalised place descriptors."""

    def __init__(self, device: str = "cpu"):
        self.device = torch.device(device)

        backbone = models.resnet18(weights=models.ResNet18_Weights.IMAGENET1K_V1)
        # Keep everything up to (and including) layer4; discard avgpool + fc
        self.encoder = nn.Sequential(*list(backbone.children())[:-2])
        self.pool = GeM(p=3.0)
        self.encoder.eval().to(self.device)
        self.pool.eval().to(self.device)

        self.transform = T.Compose([
            T.Resize((224, 224)),
            T.ToTensor(),
            T.Normalize(mean=[0.485, 0.456, 0.406],
                        std=[0.229, 0.224, 0.225]),
        ])

    @torch.no_grad()
    def encode(self, rgb_path: str) -> np.ndarray:
        """Return a 512-dim L2-normalised descriptor for one image."""
        img = Image.open(rgb_path).convert("RGB")
        x = self.transform(img).unsqueeze(0).to(self.device)
        feat = self.encoder(x)          # (1, 512, H', W')
        feat = self.pool(feat)          # (1, 512)
        feat = nn.functional.normalize(feat, p=2, dim=1)
        return feat.squeeze(0).cpu().numpy()

    def encode_keyframes(self, pairs: list, kf_indices: list) -> np.ndarray:
        """Encode all keyframes for one robot.

        Args:
            pairs:      list of (rgb_path, depth_path, timestamp) for every frame
            kf_indices: indices into `pairs` that are keyframes

        Returns:
            (N_kf, 512) descriptor matrix, one row per keyframe
        """
        descs = []
        for idx in kf_indices:
            rgb_path, _, _ = pairs[idx]
            descs.append(self.encode(rgb_path))
        if not descs:
            return np.empty((0, 512), dtype=np.float32)
        return np.stack(descs)          # (N_kf, 512)


# ---------------------------------------------------------------------------
# Matching
# ---------------------------------------------------------------------------

def find_place_matches(
    desc1: np.ndarray,
    desc2: np.ndarray,
    top_k: int = 25,
    min_similarity: float = 0.75,
    min_separation: int = 5,
) -> list:
    """Find the top-K most visually similar cross-robot keyframe pairs.

    Descriptors must already be L2-normalised (cosine sim = dot product).

    Args:
        desc1, desc2:   (N1, D) and (N2, D) descriptor matrices
        top_k:          max number of matches to return per robot pair
        min_similarity: minimum cosine similarity to accept
        min_separation: reject a match if the row or column index is within
                        this many keyframes of an already-accepted match
                        (prevents clusters of redundant nearby constraints)

    Returns:
        List of (i, j, similarity) tuples sorted by descending similarity.
    """
    sim = desc1 @ desc2.T           # (N1, N2) cosine similarities

    # Sort all entries by descending similarity
    order = np.argsort(sim.ravel())[::-1]

    matches = []
    used_i = set()
    used_j = set()

    for flat in order:
        if len(matches) >= top_k:
            break
        i, j = np.unravel_index(flat, sim.shape)
        s = float(sim[i, j])
        if s < min_similarity:
            break
        # Skip if too close to an already-accepted index (redundancy filter)
        if any(abs(int(i) - ai) < min_separation for ai in used_i):
            continue
        if any(abs(int(j) - aj) < min_separation for aj in used_j):
            continue
        matches.append((int(i), int(j), s))
        used_i.add(int(i))
        used_j.add(int(j))

    return matches
