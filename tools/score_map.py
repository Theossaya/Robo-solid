"""Score the saved SLAM map against the world ground truth (Stage 5).

Ground truth = collision primitives of the generated world that intersect the LiDAR scan plane, projected to plan
view and shifted into the map frame (map origin = home pose).
  precision  : occupied map cells within TOL of a ground-truth obstacle outline / all occupied cells
  recall     : ground-truth outline samples with an occupied cell within TOL / all samples (occluded faces count as misses,
               so this is a lower bound)
  free_inside: map cells marked FREE that lie inside a ground-truth obstacle (should be ~0)
Writes results/stage5/map_score.json and results/stage5/map_overlay.png.
"""
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
MAPS = ROOT / "ros2_ws/src/rover_navigation/maps"
SPEC = ROOT / "ros2_ws/src/rover_gazebo/worlds/industrial_plant_spec.json"
OUT = ROOT / "results/stage5"
TOL = 0.10


def read_pgm(path):
    data = path.read_bytes()
    parts, i = [], 0
    while len(parts) < 4:
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b"#":
            while data[i:i + 1] != b"\n":
                i += 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        parts.append(data[i:j])
        i = j
    w, h = int(parts[1]), int(parts[2])
    return np.frombuffer(data[i + 1:i + 1 + w * h], dtype=np.uint8).reshape(h, w)


def gt_shapes(zscan):
    spec = json.loads(SPEC.read_text())
    hx, hy = spec["home"][0], spec["home"][1]
    shapes = []
    for p in spec["primitives"]:
        if not p["collide"]:
            continue
        x, y, z = p["pose"]
        if p["kind"] == "box":
            sx, sy, sz = p["size"]
            if z - sz / 2 <= zscan <= z + sz / 2:
                shapes.append(("rect", x - hx, y - hy, sx, sy, p["name"]))
        else:
            r, h = p["size"]
            ax = p.get("axis", "z")
            if ax == "z" and z - h / 2 <= zscan <= z + h / 2:
                shapes.append(("circ", x - hx, y - hy, r, r, p["name"]))
            elif ax in ("x", "y") and abs(z - zscan) <= r:
                half = math.sqrt(max(r * r - (z - zscan) ** 2, 0))
                sx, sy = (h, 2 * half) if ax == "x" else (2 * half, h)
                shapes.append(("rect", x - hx, y - hy, sx, sy, p["name"]))
    return shapes


def dist(px, py, s):
    k, cx, cy, a, b, _ = s
    if k == "circ":
        return np.hypot(px - cx, py - cy) - a          # negative inside
    dx, dy = np.abs(px - cx) - a / 2, np.abs(py - cy) - b / 2
    out = np.hypot(np.maximum(dx, 0), np.maximum(dy, 0))
    return np.where((dx > 0) | (dy > 0), out, np.maximum(dx, dy))


def outline(s, step=0.05):
    k, cx, cy, a, b, _ = s
    if k == "circ":
        n = max(8, int(2 * math.pi * a / step))
        t = np.linspace(0, 2 * math.pi, n, endpoint=False)
        return np.c_[cx + a * np.cos(t), cy + a * np.sin(t)]
    pts = []
    for (x0, y0), (x1, y1) in (((-a / 2, -b / 2), (a / 2, -b / 2)), ((a / 2, -b / 2), (a / 2, b / 2)),
                               ((a / 2, b / 2), (-a / 2, b / 2)), ((-a / 2, b / 2), (-a / 2, -b / 2))):
        n = max(2, int(math.hypot(x1 - x0, y1 - y0) / step))
        for t in np.linspace(0, 1, n, endpoint=False):
            pts.append((cx + x0 + t * (x1 - x0), cy + y0 + t * (y1 - y0)))
    return np.array(pts)


def main():
    meta = yaml.safe_load((MAPS / "industrial_plant.yaml").read_text())
    img = read_pgm(MAPS / meta["image"])
    res, (ox, oy, _) = meta["resolution"], meta["origin"]
    neg = meta.get("negate", 0)
    occ_v = img if neg else 255 - img                           # occupancy probability * 255
    occupied = occ_v >= meta["occupied_thresh"] * 255
    free = occ_v <= meta["free_thresh"] * 255
    h, w = img.shape
    ys, xs = np.mgrid[0:h, 0:w]
    mx = ox + (xs + 0.5) * res
    my = oy + (h - 1 - ys + 0.5) * res                           # image row 0 = top
    params = yaml.safe_load((ROOT / "config/robot_params.yaml").read_text())
    zscan = params["geometry"]["ground_clearance"] + params["geometry"]["chassis_height"] + params["sensors"]["lidar"]["z_above_deck"]
    shapes = gt_shapes(zscan)
    dmin = np.full(img.shape, np.inf)
    for s in shapes:
        dmin = np.minimum(dmin, dist(mx, my, s))
    occ_d = dmin[occupied]
    precision = float(np.mean(occ_d <= TOL)) if occ_d.size else 0.0
    free_inside = int(np.sum(free & (dmin < -res)))
    occ_pts = np.c_[mx[occupied], my[occupied]]
    hits, total = 0, 0
    for s in shapes:
        for px, py in outline(s):
            total += 1
            if occ_pts.size and np.min(np.hypot(occ_pts[:, 0] - px, occ_pts[:, 1] - py)) <= TOL:
                hits += 1
    out = {"map": meta["image"], "resolution": res, "scan_plane_z_m": zscan, "tolerance_m": TOL,
           "occupied_cells": int(occupied.sum()), "free_cells": int(free.sum()),
           "precision": round(precision, 4), "recall_lower_bound": round(hits / total, 4) if total else None,
           "free_cells_inside_obstacles": free_inside, "gt_obstacles_in_scan_plane": [s[5] for s in shapes],
           "phantom_cells_over_0p2m": int(np.sum(occ_d > 0.2))}
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "map_score.json").write_text(json.dumps(out, indent=2))
    fig, ax = plt.subplots(figsize=(11, 7))
    ax.imshow(img, cmap="gray", extent=(ox, ox + w * res, oy, oy + h * res))
    for s in shapes:
        o = outline(s)
        ax.plot(np.r_[o[:, 0], o[:1, 0]], np.r_[o[:, 1], o[:1, 1]], color="red", lw=0.8)
    ax.set_title(f"SLAM map vs ground truth (red, scan plane z={zscan:.3f} m): precision {precision:.1%}, "
                 f"recall >= {out['recall_lower_bound']:.1%}", fontsize=10)
    ax.set_xlabel("map x [m]"); ax.set_ylabel("map y [m]")
    fig.tight_layout()
    fig.savefig(OUT / "map_overlay.png", dpi=110)
    print(json.dumps({k: v for k, v in out.items() if k != "gt_obstacles_in_scan_plane"}, indent=1))


if __name__ == "__main__":
    main()
