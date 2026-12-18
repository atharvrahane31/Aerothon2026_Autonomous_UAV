"""
stn_quad.py -- Spatial-Transformer-style QR corner regressor.

    gray crop  ->  CNN  ->  4 corners (normalised 0..1 in the crop)
                        ->  homography  ->  differentiable warp to an upright N x N square

Used by:
    train_stn.py          (training, with the differentiable warp loss)
    qr_pipeline_stn.py    (inference, via load_quad_stn / quad_from_net)

Corner order is clockwise on screen (TL, TR, BR, BL) but the starting corner is
arbitrary: a QR code is 4-fold rotation symmetric apart from its finder patterns,
so training uses a min-over-4-cyclic-shifts loss. The pipeline's 4-rotation
matching takes care of the rest.
"""
import cv2
import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F

IMG = 96            # network input size (square, grayscale)

_BASE = torch.tensor([[0.10, 0.10], [0.90, 0.10], [0.90, 0.90], [0.10, 0.90]], dtype=torch.float32)
_UNIT = torch.tensor([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]], dtype=torch.float32)


def _block(i, o):
    return nn.Sequential(
        nn.Conv2d(i, o, 3, padding=1, bias=False), nn.BatchNorm2d(o), nn.ReLU(inplace=True),
        nn.Conv2d(o, o, 3, padding=1, bias=False), nn.BatchNorm2d(o), nn.ReLU(inplace=True),
        nn.MaxPool2d(2))


class QuadSTN(nn.Module):
    """Localisation network: (B,1,96,96) -> (B,4,2) corners in normalised crop coordinates."""

    def __init__(self):
        super().__init__()
        self.features = nn.Sequential(_block(1, 24), _block(24, 48), _block(48, 96), _block(96, 128))  # 96 -> 6
        self.head = nn.Sequential(
            nn.Flatten(),
            nn.Linear(128 * 6 * 6, 256), nn.ReLU(inplace=True), nn.Dropout(0.1),
            nn.Linear(256, 8))
        nn.init.zeros_(self.head[-1].weight)        # start at a centred square (BASE)
        nn.init.zeros_(self.head[-1].bias)
        self.register_buffer("base", _BASE.clone())

    def forward(self, x):
        return self.base + self.head(self.features(x)).view(-1, 4, 2)


# ------------------------------------------------------------
#  Differentiable homography + warp  (this is the "STN" part)
# ------------------------------------------------------------
def homography(src, dst):
    """Solve H (B,3,3) with dst ~ H @ src for 4 point pairs. src,dst: (B,4,2)."""
    x, y = src[..., 0], src[..., 1]
    u, v = dst[..., 0], dst[..., 1]
    z, o = torch.zeros_like(x), torch.ones_like(x)
    r1 = torch.stack([x, y, o, z, z, z, -u * x, -u * y], -1)
    r2 = torch.stack([z, z, z, x, y, o, -v * x, -v * y], -1)
    A = torch.cat([r1, r2], 1)                       # (B,8,8)
    b = torch.cat([u, v], 1).unsqueeze(-1)           # (B,8,1)
    h = torch.linalg.solve(A, b).squeeze(-1)         # (B,8)
    h = torch.cat([h, torch.ones_like(h[:, :1])], 1)
    return h.view(-1, 3, 3)


def warp_to_square(img, quad, out):
    """
    img: (B,1,H,W) crop, quad: (B,4,2) predicted corners (normalised 0..1).
    Returns the crop resampled so that the quad becomes an upright out x out square.
    """
    B = img.shape[0]
    sq = _UNIT.to(img).unsqueeze(0).expand(B, -1, -1)
    Hm = homography(sq, quad)                        # square -> quad
    t = (torch.arange(out, device=img.device, dtype=img.dtype) + 0.5) / out
    gy, gx = torch.meshgrid(t, t, indexing="ij")
    pts = torch.stack([gx, gy, torch.ones_like(gx)], -1).view(1, -1, 3).expand(B, -1, -1)
    P = pts @ Hm.transpose(1, 2)                     # (B,N,3)
    xy = P[..., :2] / P[..., 2:].clamp(min=1e-6)
    grid = (xy * 2.0 - 1.0).view(B, out, out, 2)
    return F.grid_sample(img, grid, mode="bilinear", padding_mode="border", align_corners=False)


# ------------------------------------------------------------
#  Losses
# ------------------------------------------------------------
def corner_loss(pred, gt):
    """L1 on corners, minimum over the 4 cyclic starting corners. pred,gt: (B,4,2)."""
    ls = torch.stack([(pred - torch.roll(gt, -k, 1)).abs().mean((1, 2)) for k in range(4)], 1)
    return ls.min(1).values.mean()


def warp_loss(img, pred, clean, out):
    """
    L1 between the STN-warped crop and the clean upright QR (dark=0, light=1),
    minimum over the 4 possible 90-degree rotations. clean: (B,1,n,n).
    """
    warped = warp_to_square(img, pred, out)
    clean_up = F.interpolate(clean, size=(out, out), mode="nearest")
    ls = torch.stack([(warped - torch.rot90(clean_up, k, (2, 3))).abs().mean((1, 2, 3))
                      for k in range(4)], 1)
    return ls.min(1).values.mean()


# ------------------------------------------------------------
#  Inference helpers (used by the pipeline)
# ------------------------------------------------------------
def load_quad_stn(path, device="cpu"):
    ckpt = torch.load(path, map_location=device)
    net = QuadSTN().to(device)
    net.load_state_dict(ckpt["state"] if "state" in ckpt else ckpt)
    net.eval()
    return net


@torch.no_grad()
def quad_from_net(net, gray, device="cpu"):
    """gray: uint8 HxW. Returns 4 corners (4,2) float32 in pixel coordinates of `gray`."""
    h, w = gray.shape[:2]
    x = cv2.resize(gray, (IMG, IMG), interpolation=cv2.INTER_AREA).astype(np.float32) / 255.0
    x = torch.from_numpy(x)[None, None].to(device)
    q = net(x)[0].cpu().numpy()
    return (q * np.array([w, h], np.float32)).astype(np.float32)