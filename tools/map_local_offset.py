"""Local map alignment check (Stage 5): best-fit shift of the SLAM map against the world ground truth, per region.

For each region, the occupied map cells are shifted on a +-0.30 m grid; the shift minimising their mean distance to the
ground-truth obstacle outlines is the local map offset (map -> truth). A clean global map has ~0 everywhere; a local
offset shows where AMCL will be pulled away from the true pose. Writes results/stage5/map_local_offset.json.
"""
import json
import sys
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from score_map import MAPS, OUT, ROOT, dist, gt_shapes, read_pgm  # noqa: E402

REGIONS = {  # map frame (world - home): name -> (xmin, xmax, ymin, ymax)
    "home (world x 0-4, y 0-4.3)": (-1.2, 2.8, -2.0, 2.3),
    "corridor R1 (x 4-11, y 2.9-4.3)": (2.8, 9.8, 0.85, 2.3),
    "north area (x 4-11, y 4.3-10)": (2.8, 9.8, 2.3, 8.0),
    "east R2 / dead-end (x 11-16)": (9.8, 14.8, -2.0, 8.0),
    "south (x 4-11, y 0-2.85)": (2.8, 9.8, -2.0, 0.85),
}


def main():
    meta = yaml.safe_load((MAPS / "industrial_plant.yaml").read_text())
    img = read_pgm(MAPS / meta["image"])
    res, (ox, oy, _) = meta["resolution"], meta["origin"]
    occ_v = img if meta.get("negate", 0) else 255 - img
    occupied = occ_v >= meta["occupied_thresh"] * 255
    h, w = img.shape
    ys, xs = np.nonzero(occupied)
    mx = ox + (xs + 0.5) * res
    my = oy + (h - 1 - ys + 0.5) * res
    p = yaml.safe_load((ROOT / "config/robot_params.yaml").read_text())
    zscan = p["geometry"]["ground_clearance"] + p["geometry"]["chassis_height"] + p["sensors"]["lidar"]["z_above_deck"]
    shapes = gt_shapes(zscan)
    grid = np.arange(-0.30, 0.3001, 0.025)
    out = {}
    for name, (x0, x1, y0, y1) in REGIONS.items():
        sel = (mx >= x0) & (mx < x1) & (my >= y0) & (my < y1)
        px, py = mx[sel], my[sel]
        best = None
        for dx in grid:
            for dy in grid:
                d = np.full(px.shape, np.inf)
                for s in shapes:
                    d = np.minimum(d, np.abs(dist(px + dx, py + dy, s)))
                m = float(np.mean(np.minimum(d, 0.5)))
                if best is None or m < best[0]:
                    best = (m, dx, dy)
        d0 = np.full(px.shape, np.inf)
        for s in shapes:
            d0 = np.minimum(d0, np.abs(dist(px, py, s)))
        out[name] = {"cells": int(sel.sum()), "mean_dist_unshifted_m": round(float(np.mean(np.minimum(d0, 0.5))), 4),
                     "best_shift_m": [round(best[1], 3), round(best[2], 3)], "mean_dist_shifted_m": round(best[0], 4)}
        print(f"{name:34s} cells {sel.sum():5d}  mean d {out[name]['mean_dist_unshifted_m']:.3f} m -> "
              f"shift ({best[1]:+.3f}, {best[2]:+.3f}) m gives {best[0]:.3f} m")
    (OUT / "map_local_offset.json").write_bytes(json.dumps(out, indent=2).encode())


if __name__ == "__main__":
    main()
