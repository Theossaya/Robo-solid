"""Build severity masks from the two CC BY 4.0 Roboflow COCO exports (Stage 6, D-086).

Mask codes (uint8 PNG, one per image):
  0   background (unannotated pixels, "no corrosion" regions, images without annotations)
  1   mild corrosion       2  moderate corrosion       3  severe corrosion      (subsea polygons)
  4   corrosion, severity unknown                                             (in-pipe polygons)
  255 ignore: inside box-only annotations (corrosion present but its pixels are unknown)
Splits are kept as published: train/valid/test of each dataset are merged into train/valid/test. The test images are
held out (real photographs) and used only for the final evaluation.

Usage: prepare_masks.py [data_root]   ->  <data_root>/prepared/{train,valid,test}/{images,masks}/ + manifest.json
"""
import json
import shutil
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(sys.argv[1] if len(sys.argv) > 1 else Path.home() / "perception_data")
OUT = ROOT / "prepared"
CODES = {"mild-corrosion": 1, "medium-corrosion": 2, "severe-corrosion": 3,
         "corrosion-cracks-deformation": 4, "corrosion": 4,
         "no-corrosion": 0, "no corrosion": 0}
DRAW_ORDER = [0, 4, 1, 2, 3]       # later codes win where polygons overlap (severe over moderate over mild ...)
CLASS_NAMES = ["background", "mild", "moderate", "severe"]


def polygons(a):
    seg = a.get("segmentation")
    if not isinstance(seg, list):
        return []
    return [np.asarray(p, dtype=np.float32).reshape(-1, 2) for p in seg if len(p) >= 6]


def build(ds, split, manifest):
    src = ROOT / ds / split
    d = json.loads((src / "_annotations.coco.json").read_text())
    cats = {c["id"]: c["name"] for c in d["categories"]}
    anns = {}
    for a in d["annotations"]:
        anns.setdefault(a["image_id"], []).append(a)
    out_i, out_m = OUT / split / "images", OUT / split / "masks"
    out_i.mkdir(parents=True, exist_ok=True)
    out_m.mkdir(parents=True, exist_ok=True)
    for im in d["images"]:
        h, w = im["height"], im["width"]
        mask = np.zeros((h, w), np.uint8)
        a_list = anns.get(im["id"], [])
        # box-only corrosion annotations: pixels unknown -> ignore
        for a in a_list:
            if not polygons(a) and CODES.get(cats[a["category_id"]], 0) != 0:
                x, y, bw, bh = (int(round(v)) for v in a["bbox"])
                mask[max(y, 0):y + bh, max(x, 0):x + bw] = 255
        for code in DRAW_ORDER:
            for a in a_list:
                if CODES.get(cats[a["category_id"]]) != code:
                    continue
                for p in polygons(a):
                    cv2.fillPoly(mask, [np.round(p).astype(np.int32)], int(code))
        stem = f"{ds}__{Path(im['file_name']).stem}"
        shutil.copyfile(src / im["file_name"], out_i / f"{stem}.jpg")
        cv2.imwrite(str(out_m / f"{stem}.png"), mask)
        vals, counts = np.unique(mask, return_counts=True)
        manifest.append({"split": split, "dataset": ds, "stem": stem,
                         "pixels": {int(v): int(c) for v, c in zip(vals, counts)}})


def main():
    if OUT.exists():
        shutil.rmtree(OUT)
    manifest = []
    for ds in ("subsea", "inpipe"):
        for split in ("train", "valid", "test"):
            build(ds, split, manifest)
    (OUT / "manifest.json").write_text(json.dumps({"codes": {"0": "background", "1": "mild", "2": "moderate", "3": "severe",
                                                            "4": "corrosion, severity unknown", "255": "ignore"},
                                                  "images": manifest}, indent=1))
    for split in ("train", "valid", "test"):
        rows = [m for m in manifest if m["split"] == split]
        tot = {}
        for m in rows:
            for k, v in m["pixels"].items():
                tot[k] = tot.get(k, 0) + v
        s = sum(tot.values())
        print(f"{split}: {len(rows)} images; pixel share " + ", ".join(f"{k}: {100 * v / s:.1f}%" for k, v in sorted(tot.items())))


if __name__ == "__main__":
    main()
