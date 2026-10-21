"""Rank held-out TEST images by labelled severity and make a contact sheet (texture selection, Stage 6 follow-up).

Only test-split photos are candidates: the model never trained on them. For each image the labelled pixel shares of
mild / moderate / severe / unknown-severity corrosion are listed; a contact sheet shows the top candidates per level.
Usage: texture_candidates.py <sheet.png>
"""
import json
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path.home() / "perception_data" / "prepared"
man = [m for m in json.loads((ROOT / "manifest.json").read_text())["images"] if m["split"] == "test"]


def share(m, k):
    tot = sum(m["pixels"].values())
    return m["pixels"].get(str(k), m["pixels"].get(k, 0)) / tot


levels = {
    "heavy (severe)": sorted(man, key=lambda m: -share(m, 3))[:6],
    "moderate": sorted(man, key=lambda m: -share(m, 2))[:6],
    "light (mild)": sorted(man, key=lambda m: -share(m, 1))[:6],
    "clean": [m for m in man if all(share(m, k) == 0 for k in (1, 2, 3, 4, 255))][:6],
}
rows = []
for name, ms in levels.items():
    print(f"== {name}")
    tiles = []
    for i, m in enumerate(ms):
        print(f"  [{i}] {m['stem'][:60]}  mild {share(m, 1):.2f} mod {share(m, 2):.2f} sev {share(m, 3):.2f} "
              f"unk {share(m, 4):.2f} ign {share(m, 255):.2f}")
        img = cv2.resize(cv2.imread(str(ROOT / "test" / "images" / f"{m['stem']}.jpg")), (200, 200))
        cv2.putText(img, f"{name[:5]} {i}", (5, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
        tiles.append(img)
    while len(tiles) < 6:
        tiles.append(np.zeros((200, 200, 3), np.uint8))
    rows.append(np.hstack(tiles))
cv2.imwrite(sys.argv[1], np.vstack(rows))
