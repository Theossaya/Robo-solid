"""Crop real-photo corrosion textures from held-out TEST images (never trained on) for the Gazebo world.

Each texture is the largest square window (>= 90 % of its pixels labelled with the class) inside the labelled region,
or a fixed crop where the whole photo carries one label or no label, resized to 512 px. Output: ros2_ws/src/rover_gazebo/worlds/textures/<name>.jpg + textures.json (source file,
licence, crop, labelled shares). Usage: make_textures.py
"""
import json
from pathlib import Path

import cv2
import numpy as np

ROOT = Path.home() / "perception_data" / "prepared" / "test"
OUT = Path(__file__).resolve().parents[1] / "ros2_ws/src/rover_gazebo/worlds/textures"
SOURCES = {   # name: (stem prefix, mask class or None, fixed crop as fractions (x0, y0, x1, y1) if None)
    "corrosion_heavy": ("subsea__positive-21-_jpg", 3, None),
    "corrosion_moderate": ("subsea__rwater-part-hull-ship-dry-docked", None, (0.0, 0.70, 0.30, 1.0)),   # rust plate, no shaft
    "corrosion_light": ("subsea__old-school-bus", None, (0.235, 0.40, 0.33, 0.495)),   # side panels only, clear of bush, watermark and wheel arch (~61 px; the sim camera resolves ~120 px of a pipe); pipe-flange mild region was only 64 px
    "clean_steel": ("subsea__file_jpg", None, (0.62, 0.25, 0.90, 0.53)),   # brushed steel cylinder
}
DATASETS = {"subsea": "Corrosion Detection in Subsea Pipelines v3, Roboflow Universe, CC BY 4.0",
            "inpipe": "in pipe corrosion v1, Roboflow Universe, CC BY 4.0"}


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    meta = {}
    for name, (prefix, cls, frac) in SOURCES.items():
        img_path = next((ROOT / "images").glob(f"{prefix}*.jpg"))
        img = cv2.imread(str(img_path))
        mask = cv2.imread(str(ROOT / "masks" / f"{img_path.stem}.png"), cv2.IMREAD_GRAYSCALE)
        h, w = mask.shape
        if cls is not None:
            ii = cv2.integral((mask == cls).astype(np.uint8))
            box = None
            for side in range(min(h, w), 63, -16):                # largest square window that is >= 90 % class
                best = None
                for y0 in range(0, h - side + 1, 8):
                    for x0 in range(0, w - side + 1, 8):
                        f = (ii[y0 + side, x0 + side] - ii[y0, x0 + side] - ii[y0 + side, x0] + ii[y0, x0]) / side ** 2
                        if f >= 0.9 and (best is None or f > best[0]):
                            best = (f, x0, y0)
                if best:
                    box = (best[1], best[2], best[1] + side, best[2] + side)
                    break
        else:
            box = (int(frac[0] * w), int(frac[1] * h), int(frac[2] * w), int(frac[3] * h))
        crop = img[box[1]:box[3], box[0]:box[2]]
        cv2.imwrite(str(OUT / f"{name}.jpg"), cv2.resize(crop, (512, 512), interpolation=cv2.INTER_AREA),
                    [cv2.IMWRITE_JPEG_QUALITY, 90])
        sub = mask[box[1]:box[3], box[0]:box[2]]
        shares = {c: round(float((sub == v).mean()), 3) for c, v in (("mild", 1), ("moderate", 2), ("severe", 3))}
        ds = img_path.stem.split("__")[0]
        meta[name] = {"source_image": img_path.name, "source_split": "test (held out; never trained on)",
                      "dataset": DATASETS[ds], "crop_px": [int(v) for v in box], "labelled_share_in_crop": shares}
        print(name, box, shares)
    (OUT / "textures.json").write_text(json.dumps(meta, indent=2), newline="\n")


if __name__ == "__main__":
    main()
