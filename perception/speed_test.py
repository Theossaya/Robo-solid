"""Steady-state CPU training speed per image at a few input sizes (uses only cached weights; no download)."""
import os
import time

import torch
from torch.utils.data import DataLoader

from seg_common import CorrosionSeg, build_model, partial_ce

torch.set_num_threads(os.cpu_count())
model = build_model(pretrained=False)          # ImageNet backbone from the torch cache
cw = torch.tensor([1.0, 9.0, 5.5, 2.4])
opt = torch.optim.AdamW(model.parameters(), lr=1e-4)
for size, batch in ((256, 8), (320, 8), (384, 8)):
    dl = iter(DataLoader(CorrosionSeg("train", size, augment=True), batch_size=batch, shuffle=True))
    times = []
    for i in range(4):
        x, y = next(dl)
        t0 = time.time()
        out = model(x)
        loss = partial_ce(out["out"], y, cw) + 0.4 * partial_ce(out["aux"], y, cw)
        opt.zero_grad()
        loss.backward()
        opt.step()
        if i:                                   # skip warm-up batch
            times.append((time.time() - t0) / batch)
    per = sum(times) / len(times)
    print(f"size {size}: {per:.3f} s/image -> one epoch (505 images) ~{505 * per / 60:.1f} min", flush=True)
