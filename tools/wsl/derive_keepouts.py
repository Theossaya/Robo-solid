"""Derive operational keepout zones from the SLAM map and the rover's clearance requirement (D-105).

Usage (ROS sourced): derive_keepouts.py  -> results/stage7/keepout_derivation.json (all candidate passages + selection)

Rule. Free cells are known-free map cells (unknown counts as blocked). D = distance to the nearest non-free cell.
  r_ins  = inscribed radius of the costmap footprint (NavFn treats centres closer than this as blocked)
  r_turn = half the footprint diagonal + navigation.keepout_derivation.localisation_margin (room to turn on the spot)
A centre cell is in a turn-limited passage if D >= r_ins (NavFn can plan through it) but no cell with D >= r_turn lies
within r_turn - r_ins of it (morphological opening residue): the passage is narrower than 2 r_turn everywhere there.
Selection (user decision, D-105): the equipment-cluster passages between pumps P101/P102, vessel V201 and the north
wall, which no mission route uses. Each selected zone is the component's bounding box grown by one map cell; it spans
the passage cross-section, so no planned centre path can cross it. The robot footprint, padding and inflation are
unchanged.
"""
import json
import math
import os
from pathlib import Path

import cv2
import numpy as np
import yaml

REPO = Path(os.environ.get("ROVER_REPO", "/mnt/c/Users/Blue/Robo-solid"))
NAV = REPO / "ros2_ws/src/rover_navigation"
# equipment cluster (world frame, tools/gen_world.py): pump boxes and vessel V201
CLUSTER = {"pump_p101": ("box", 6.0, 6.5, 1.0, 0.6), "pump_p102": ("box", 6.0, 8.6, 1.0, 0.6),
           "vessel_v201": ("cyl", 8.0, 7.5, 0.6), "wall_n": ("box", 8.0, 10.1, 16.4, 0.2)}


def obstacle_distance(name, x, y):
    k = CLUSTER[name]
    if k[0] == "cyl":
        return math.hypot(x - k[1], y - k[2]) - k[3]
    dx, dy = abs(x - k[1]) - k[3] / 2, abs(y - k[2]) - k[4] / 2
    return math.hypot(max(dx, 0), max(dy, 0)) if (dx > 0 or dy > 0) else max(dx, dy)


def main():
    p = yaml.safe_load((REPO / "config/robot_params.yaml").read_text())
    margin = p["navigation"]["keepout_derivation"]["localisation_margin"]
    nav2 = yaml.safe_load((NAV / "config/nav2_params.yaml").read_text())
    fp = yaml.safe_load(nav2["global_costmap"]["global_costmap"]["ros__parameters"]["footprint"])
    hx, hy = max(abs(v[0]) for v in fp), max(abs(v[1]) for v in fp)
    r_ins, r_turn = min(hx, hy), math.hypot(hx, hy) + margin
    meta = yaml.safe_load((NAV / "maps/industrial_plant.yaml").read_text())
    img = cv2.imread(str(NAV / "maps" / meta["image"]), cv2.IMREAD_UNCHANGED)
    res, (ox, oy, _) = meta["resolution"], meta["origin"]
    h, w = img.shape
    home = yaml.safe_load((NAV / "config/stations.yaml").read_text())["home"]["world"]
    free = (img >= int(255 * (1 - meta["free_thresh"]))).astype(np.uint8)
    dist = cv2.distanceTransform(free, cv2.DIST_L2, 5) * res
    k = int(math.ceil((r_turn - r_ins) / res)) * 2 + 1
    reach = cv2.dilate((dist >= r_turn).astype(np.uint8), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))) > 0
    cand = ((dist >= r_ins) & ~reach).astype(np.uint8)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(cand, 8)
    comps, selected = [], []
    for i in range(1, n):
        x, y, ww, hh, area = (int(v) for v in stats[i])
        if area < 4:
            continue
        mx = [ox + x * res, ox + (x + ww) * res]
        my = [oy + (h - (y + hh)) * res, oy + (h - y) * res]
        wx, wy = [v + home["x"] for v in mx], [v + home["y"] for v in my]
        cx, cy = sum(wx) / 2, sum(wy) / 2
        width = round(2 * float(dist[lab == i].max()), 2)
        near = sorted((round(obstacle_distance(o, cx, cy), 2), o) for o in CLUSTER)
        inside_hall = 0.0 < cx < 16.0 and 0.0 < cy < 10.0
        inside_obstacle = near[0][0] < 0                    # e.g. the hollow interior of a vessel in the SLAM map
        between = [o for d, o in near if d < 0.8]
        c = {"id": i, "world": {"x": [round(v, 2) for v in wx], "y": [round(v, 2) for v in wy]}, "cells": area,
             "width_m": width, "between": between}
        comps.append(c)
        if inside_hall and not inside_obstacle and len(between) >= 2:
            g = res                                          # grow by one cell so the zone meets both obstacles' blocked bands
            zone = {"name": f"turn-limited passage {' / '.join(between[:2])} ({width:.2f} m)",
                    "x": [round(wx[0] - g, 2), round(wx[1] + g, 2)], "y": [round(wy[0] - g, 2), round(wy[1] + g, 2)]}
            selected.append(zone)
    out = {"rule": __doc__.split("Rule. ")[1].split("\nSelection")[0].strip(),
           "parameters": {"r_ins_m": round(r_ins, 3), "r_turn_m": round(r_turn, 3), "turning_requirement_width_m": round(2 * r_turn, 2),
                          "localisation_margin_m": margin, "footprint_half_m": [hx, hy], "map": meta["image"], "resolution_m": res},
           "candidates": comps, "selected_zones": selected}
    (REPO / "results/stage7").mkdir(parents=True, exist_ok=True)
    (REPO / "results/stage7/keepout_derivation.json").write_text(json.dumps(out, indent=2))
    print(json.dumps(out["parameters"]))
    for z in selected:
        print(z)


if __name__ == "__main__":
    main()
