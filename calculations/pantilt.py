"""Pan/tilt head clearance and cable-route pinch analysis (Stage 3 closure, items 1-2).

Geometry is taken from config/robot_params.yaml (same values the CAD uses). Frame: yoke frame,
origin on the tilt axis, x forward, y left, z up. Everything on the yoke (base plate, arms,
cable route) rotates with pan, and so does the head, so pan does not change any head-to-yoke
or head-to-cable distance; only tilt does. The pan housing is a solid of revolution about the
pan axis, so its distance to the head is also pan-independent.

Head = box (x +-hx, y +-hy, z +-hz) with optional chamfer c on the four edges parallel to the
tilt axis, plus lens bosses / hoods on the front face. Tilt t > 0 = camera up.
"""
import json
import math

import numpy as np

from calculations.params import ROOT, load, val


def geometry(p: dict) -> dict:
    pk, g, s = p["packaging"], p["geometry"], p["sensors"]
    hx, hy, hz = (v / 2 for v in s["head_size"])
    plate_top = -(g["tilt_axis_above_pan"] - pk["pan_housing"]["height"]) + pk["tilt_yoke"]["thickness"]
    t = pk["tilt_yoke"]["thickness"]
    w = pk["tilt_yoke"]["width"]
    c = pk.get("head_edge_chamfer", 0.0)
    rc = pk.get("head_rear_cover")
    hg = pk.get("head_cable_gland")
    return {
        "chamfer": c,
        "rear_cover": (rc["thickness"], hy - rc["inset"], hz - c - rc["inset"]) if rc else None,
        "gland": (hg["diameter"] / 2, hg["length"]) if hg else None,
        "head": (hx, hy, hz),
        "plate": {"x": (-0.035, 0.035), "y": (-w / 2, w / 2), "z": (plate_top - t, plate_top)},
        "arms": [{"x": (-0.030, 0.030), "y": (sy * (w / 2 - t), sy * w / 2) if sy > 0 else (-w / 2, -(w / 2 - t)),
                  "z": (plate_top, plate_top + pk["tilt_yoke"]["arm_height"])} for sy in (1, -1)],
        "housing": {"r": pk["pan_housing"]["diameter"] / 2,
                    "z": (plate_top - t - pk["pan_housing"]["height"], plate_top - t)},
        "lenses": [  # (y, z, radius, x_end) of front-face protrusions: bosses today
            (0.0, 0.0, 0.016, hx + 0.012),
            (s["thermal"]["y_on_head"], 0.0, 0.012, hx + 0.012),
        ],
    }


def head_points(geo: dict, chamfer: float = 0.0, hoods: bool = False, n: int = 24, extras: bool = False) -> np.ndarray:
    """Surface sample of the head in its own frame (tilt = 0). extras: rear service cover + left gland."""
    hx, hy, hz = geo["head"]
    c = chamfer
    pts = []
    ys = np.linspace(-hy, hy, n)
    # x-z cross-section outline (chamfered rectangle), extruded along y
    outline = [(hx, -hz + c), (hx, hz - c), (hx - c, hz), (-hx + c, hz), (-hx, hz - c), (-hx, -hz + c),
               (-hx + c, -hz), (hx - c, -hz), (hx, -hz + c)]
    for (x0, z0), (x1, z1) in zip(outline[:-1], outline[1:]):
        for s in np.linspace(0, 1, n):
            for y in ys:
                pts.append((x0 + s * (x1 - x0), y, z0 + s * (z1 - z0)))
    lenses = list(geo["lenses"])
    if hoods:   # hood tube 15 mm beyond the boss, 4 mm larger radius than the lens boss
        lenses += [(y, z, r + 0.004, xe + 0.015) for (y, z, r, xe) in geo["lenses"]]
    for (y, z, r, xe) in lenses:
        for a in np.linspace(0, 2 * math.pi, 36, endpoint=False):
            for x in np.linspace(hx, xe, 6):
                pts.append((x, y + r * math.cos(a), z + r * math.sin(a)))
    if extras and geo.get("rear_cover"):
        ct, cy, cz = geo["rear_cover"]
        for yy in np.linspace(-cy, cy, n):
            for zz in np.linspace(-cz, cz, 8):
                pts.append((-hx - ct, yy, zz))
    # The left cable gland is NOT sampled here: it sits on the tilt axis (constant gap, no sweep) and is the
    # harness termination itself; it is reported separately as gland_axial_gap_mm.
    return np.array(pts)


def rot_tilt(points: np.ndarray, tilt_deg: float) -> np.ndarray:
    """Camera-up tilt = rotation about robot y by -tilt."""
    a = math.radians(-tilt_deg)
    c, s = math.cos(a), math.sin(a)
    R = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    return points @ R.T


def dist_box(pts: np.ndarray, box: dict) -> float:
    lo = np.array([box["x"][0], box["y"][0], box["z"][0]])
    hi = np.array([box["x"][1], box["y"][1], box["z"][1]])
    d = np.maximum(np.maximum(lo - pts, pts - hi), 0.0)
    out = np.linalg.norm(d, axis=1)
    inside = np.all((pts >= lo) & (pts <= hi), axis=1)
    return float(np.min(np.where(inside, -1.0, out)))


def dist_cyl_z(pts: np.ndarray, cyl: dict) -> float:
    r = np.hypot(pts[:, 0], pts[:, 1]) - cyl["r"]
    dz = np.maximum(np.maximum(cyl["z"][0] - pts[:, 2], pts[:, 2] - cyl["z"][1]), 0.0)
    inside = (r <= 0) & (dz <= 0)
    out = np.hypot(np.maximum(r, 0), dz)
    return float(np.min(np.where(inside, -1.0, out)))


def dist_polyline(pts: np.ndarray, poly: list, radius: float) -> float:
    best = np.inf
    for a, b in zip(poly[:-1], poly[1:]):
        a, b = np.array(a), np.array(b)
        ab = b - a
        if ab @ ab < 1e-12:
            continue
        t = np.clip(((pts - a) @ ab) / (ab @ ab), 0, 1)
        d = np.linalg.norm(pts - (a + t[:, None] * ab), axis=1)
        best = min(best, float(d.min()))
    return best - radius


def cable_routes(geo: dict, cable_d: float) -> dict:
    """Candidate harness routes in the yoke frame (all rotate with pan)."""
    plate, arm = geo["plate"], geo["arms"][0]
    rc = cable_d / 2
    zc_on = plate["z"][1] + rc                               # lying on the plate top
    zc_under = plate["z"][0] - rc - 0.002                    # under the plate overhang
    y_out = arm["y"][1] + rc + 0.004                         # outside the left arm
    hy = geo["head"][1]
    return {
        "R1_on_plate_to_inner_arm": [(0, 0, zc_on), (0, arm["y"][0] - rc, zc_on), (0, arm["y"][0] - rc, 0.0),
                                     (0, hy, 0.0)],
        "R2_radial_port_under_plate_outside_arm": [(0, geo["housing"]["r"], zc_under), (0, y_out, zc_under),
                                                   (0, y_out, 0.0), (0, hy + 0.002, 0.0)],
    }


def sweep(p: dict, chamfer=None, hoods=False, cable_d=0.008, step=0.5, yoke_width=None, extras=False) -> dict:
    if yoke_width is not None:
        import copy
        p = copy.deepcopy(p)
        p["packaging"]["tilt_yoke"]["width"] = yoke_width
    geo = geometry(p)
    chamfer = geo["chamfer"] if chamfer is None else chamfer
    pts0 = head_points(geo, chamfer, hoods, extras=extras)
    lo, hi = val(p["requirements"], "tilt_range_deg")
    routes = cable_routes(geo, cable_d)
    res = {k: (np.inf, None) for k in ("plate", "arms", "housing", *routes)}
    for t in np.arange(lo, hi + 1e-9, step):
        pts = rot_tilt(pts0, t)
        cand = {"plate": dist_box(pts, geo["plate"]),
                "arms": min(dist_box(pts, a) for a in geo["arms"]),
                "housing": dist_cyl_z(pts, geo["housing"])}
        for name, poly in routes.items():
            # the last 5 mm is the axial entry gland fixed to the head: exclude it
            a, b = np.array(poly[-2]), np.array(poly[-1])
            trimmed = poly[:-1] + [tuple(b + (a - b) * min(1.0, 0.005 / np.linalg.norm(a - b)))]
            near_axis = np.hypot(pts[:, 0], pts[:, 2]) > 1e-9
            cand[name] = dist_polyline(pts[near_axis], trimmed[:-1] + [trimmed[-1]], cable_d / 2) \
                if len(trimmed) > 1 else np.inf
        for k, v in cand.items():
            if v < res[k][0]:
                res[k] = (v, float(t))
    out = {k: {"min_clearance_mm": round(v * 1000, 2), "at_tilt_deg": t} for k, (v, t) in res.items()}
    if extras and geo.get("gland"):
        arm_inner = min(abs(b) for b in geo["arms"][0]["y"])
        out["gland_axial_gap_mm"] = {"min_clearance_mm": round((arm_inner - geo["head"][1] - geo["gland"][1]) * 1000, 2),
                                       "at_tilt_deg": "all (on the tilt axis, constant)"}
    return out
    # {k: {"min_clearance_mm": round(v * 1000, 2), "at_tilt_deg": t} for k, (v, t) in res.items()}


def swept_radius(geo, chamfer):
    hx, _, hz = geo["head"]
    c = chamfer
    return max(math.hypot(hx, hz - c), math.hypot(hx - c, hz))


def tolerance_stack() -> dict:
    """Worst-case and RSS stack on the head-to-yoke-plate clearance (mm). Assumed ISO 2768-m class
    machining, sheet/plate thickness tolerance and a purchased head housing."""
    items = {
        "tilt-axis bore position in yoke arms (machined)": 0.15,
        "yoke arm height / plate flatness": 0.20,
        "yoke plate thickness (6 mm plate, EN 485-4)": 0.25,
        "head housing envelope (purchased/moulded)": 0.50,
        "tilt bearing radial play + shaft fit": 0.10,
        "head mounting on tilt shaft (assembly)": 0.30,
    }
    wc = sum(items.values())
    rss = math.sqrt(sum(v * v for v in items.values()))
    return {"contributors_mm": items, "worst_case_mm": round(wc, 2), "rss_mm": round(rss, 2)}


def main():
    p = load()
    geo = geometry(p)
    cases = {
        "as_built": dict(hoods=True, extras=True),       # geometry exactly as in robot_params.yaml
        "history: v1.1 (no chamfer, 190 mm yoke, no hoods)": dict(chamfer=0.0, hoods=False, yoke_width=0.190),
        "history: v1.1 + lens hoods": dict(chamfer=0.0, hoods=True, yoke_width=0.190),
        "history: C10 chamfer only (190 mm yoke)": dict(chamfer=0.010, hoods=True, yoke_width=0.190),
    }
    out = {"params_version": p["meta"]["version"],
           "plate_top_below_tilt_axis_mm": round(-geo["plate"]["z"][1] * 1000, 1),
           "tolerance_stack": tolerance_stack(), "cases": {}}
    for name, kw in cases.items():
        sweep_res = sweep(p, **kw)
        out["cases"][name] = {"swept_radius_mm": round(swept_radius(geo, kw.get("chamfer", geo["chamfer"])) * 1000, 1),
                              "min_head_to_structure_mm": min(sweep_res[k]["min_clearance_mm"]
                                                              for k in ("plate", "arms", "housing")),
                              "sweep": sweep_res}
    path = ROOT / "calculations" / "results" / "pantilt_clearance.json"
    path.write_text(json.dumps(out, indent=2))
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
