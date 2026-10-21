"""One-batch smoke test of the segmentation pipeline (random segmentation head).

Note: build_model(pretrained=False) still loads torchvision's default ImageNet backbone
(mobilenet_v3_large-8738ca79.pth, ~21 MB, downloaded once into ~/.cache/torch; D-087)."""
import time

import torch
from torch.utils.data import DataLoader

from seg_common import CorrosionSeg, Metrics, build_model, partial_ce

ds = CorrosionSeg("train", 384, augment=True)
x, y = next(iter(DataLoader(ds, batch_size=4, shuffle=True)))
print("batch", tuple(x.shape), tuple(y.shape), "mask codes", sorted(set(y.unique().tolist())))
model = build_model(pretrained=False)
t0 = time.time()
out = model(x)
loss = partial_ce(out["out"], y, torch.tensor([1.0, 9.0, 5.5, 2.4]))
loss.backward()
print("forward+backward 4 x 384 px:", round(time.time() - t0, 2), "s; loss", round(float(loss), 4))
m = Metrics()
m.update(out["out"].argmax(1).numpy(), y.numpy())
r = m.result()
print("metrics keys ok:", sorted(k for k in r if k != "confusion"))
print("params (M):", round(sum(p.numel() for p in model.parameters()) / 1e6, 2))
