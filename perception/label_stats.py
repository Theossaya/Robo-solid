"""Label statistics of the local corrosion datasets (Stage 6, D-086): per split, per category, polygon vs box-only."""
import json
import sys
from collections import Counter
from pathlib import Path

ROOT = Path(sys.argv[1] if len(sys.argv) > 1 else Path.home() / "perception_data")


def is_polygon(a):
    seg = a.get("segmentation")
    return isinstance(seg, list) and any(len(p) >= 6 for p in seg)


for ds in ("subsea", "inpipe"):
    for split in ("train", "valid", "test"):
        f = ROOT / ds / split / "_annotations.coco.json"
        if not f.exists():
            continue
        d = json.loads(f.read_text())
        cats = {c["id"]: c["name"] for c in d["categories"]}
        poly, box = Counter(), Counter()
        for a in d["annotations"]:
            (poly if is_polygon(a) else box)[cats[a["category_id"]]] += 1
        per_img = {}
        for a in d["annotations"]:
            per_img.setdefault(a["image_id"], set()).add("poly" if is_polygon(a) else "box")
        kinds = Counter("mixed" if len(v) > 1 else next(iter(v)) for v in per_img.values())
        sizes = Counter((im["width"], im["height"]) for im in d["images"])
        print(f"{ds}/{split}: images {len(d['images'])} (no annotations {len(d['images']) - len(per_img)}), "
              f"image kinds {dict(kinds)}, sizes {dict(sizes.most_common(2))}")
        print(f"   polygons {dict(poly)}")
        print(f"   box-only {dict(box)}")
