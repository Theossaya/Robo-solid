"""Overlay preview of prepared masks (Stage 6 sanity check). Usage: mask_preview.py <out.png> [split] [n]"""
import json
import random
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path.home() / "perception_data" / "prepared"
COL = {1: (0, 255, 255), 2: (0, 140, 255), 3: (0, 0, 255), 4: (255, 0, 255), 255: (128, 128, 128)}   # BGR
out, split = sys.argv[1], (sys.argv[2] if len(sys.argv) > 2 else "train")
n = int(sys.argv[3] if len(sys.argv) > 3 else 6)
man = [m for m in json.loads((ROOT / "manifest.json").read_text())["images"] if m["split"] == split]
random.seed(3)
pick = ([m for m in man if m["dataset"] == "subsea"][:n // 2]
        + random.sample([m for m in man if m["dataset"] == "inpipe"], n - n // 2))
tiles = []
for m in pick:
    img = cv2.imread(str(ROOT / split / "images" / f"{m['stem']}.jpg"))
    mask = cv2.imread(str(ROOT / split / "masks" / f"{m['stem']}.png"), cv2.IMREAD_GRAYSCALE)
    ov = img.copy()
    for k, c in COL.items():
        ov[mask == k] = c
    t = cv2.addWeighted(img, 0.55, ov, 0.45, 0)
    cv2.putText(t, m["stem"][:28], (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    tiles.append(cv2.resize(t, (320, 320)))
rows = [np.hstack(tiles[i:i + 3]) for i in range(0, len(tiles), 3)]
cv2.imwrite(out, np.vstack(rows))
print("legend: yellow mild, orange moderate, red severe, magenta corrosion (severity unknown), grey ignore")
