"""Montage of the texture-check inspections: camera image + prediction overlay per station (results/stage6/texture_check)."""
import json
import sys
from pathlib import Path

import cv2
import numpy as np

root = Path(sys.argv[1])
rows = []
for d in sorted(p for p in root.iterdir() if p.is_dir()):
    rec = json.loads(next(d.glob("*.json")).read_text()) if list(d.glob("*.json")) else None
    if not rec:
        continue
    img = cv2.resize(cv2.imread(str(d / rec["files"]["image"])), (320, 240))
    ov = cv2.resize(cv2.imread(str(d / rec["files"]["overlay"])), (320, 240))
    r = rec["result"]
    cv2.putText(img, f"{d.name} {rec['asset_id']}", (6, 20), 0, 0.55, (255, 255, 255), 2)
    cv2.putText(ov, f"{r['severity_grade']} {100 * r['corroded_area_ratio']:.1f}% conf {r['confidence']:.2f}", (6, 20), 0, 0.55,
                (255, 255, 255), 2)
    rows.append(np.hstack([img, ov]))
cv2.imwrite(str(root / "montage.jpg"), np.vstack(rows))
print("montage rows", len(rows))
