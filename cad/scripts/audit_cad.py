"""Stage 3e: mechanical audit of rover.SLDASM. REPORTS issues only; fixes need approval (CLAUDE.md rule 6).

Writes cad/exports/audit_report.{json,md}. Robot frame: x fwd, y left (= -SW Z), z up (= SW Y).
"""
import json
import math

import pythoncom
from win32com.client import VARIANT

from swlib import ASSEMBLIES, L, P, ROOT, close_all_parts, connect, get0, open_doc

REQ = {"max_width": 0.600, "max_length": 0.800, "min_ground_clearance": 0.060}   # from requirements (R/A)


def robot_box(sw_box):
    """SolidWorks [x1,y1,z1,x2,y2,z2] -> robot {x:(lo,hi), y:(lo,hi), z:(lo,hi)}."""
    x1, y1, z1, x2, y2, z2 = sw_box
    return {"x": (min(x1, x2), max(x1, x2)), "y": (min(-z1, -z2), max(-z1, -z2)), "z": (min(y1, y2), max(y1, y2))}


def rot_transform(mu, axis: str, angle: float, pivot):
    """Rotation about a SolidWorks axis ('X','Y','Z') through pivot (SW coords). SolidWorks uses
    row vectors (p' = p.M + t), so M is the transpose of the usual column rotation."""
    c, s = math.cos(angle), math.sin(angle)
    R = {"X": [[1, 0, 0], [0, c, -s], [0, s, c]],
         "Y": [[c, 0, s], [0, 1, 0], [-s, 0, c]],
         "Z": [[c, -s, 0], [s, c, 0], [0, 0, 1]]}[axis]
    t = [pivot[i] - sum(R[i][j] * pivot[j] for j in range(3)) for i in range(3)]
    M = [R[j][i] for i in range(3) for j in range(3)]           # transpose, row-major
    data = M + t + [1.0, 0.0, 0.0, 0.0]
    return mu.CreateTransform(VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_R8, data))


def compose(mu, t_first, t_second):
    return t_first.Multiply(t_second)


def interferences(doc):
    mgr = get0(doc, "InterferenceDetectionManager")
    mgr.TreatCoincidenceAsInterference = False
    mgr.TreatSubAssembliesAsComponents = False
    mgr.IncludeMultibodyPartInterferences = False
    res = get0(mgr, "GetInterferences") or []
    out = [([get0(c, "Name2") for c in (get0(i, "Components") or [])], get0(i, "Volume") * 1e9) for i in res]
    get0(mgr, "Done")
    return out


def main():
    sw = connect()
    close_all_parts(sw)
    doc = open_doc(sw, ASSEMBLIES / "rover.SLDASM", 2)
    doc.ForceRebuild3(False)
    mu = get0(sw, "GetMathUtility")
    mu._FlagAsMethod("CreateTransform")
    # all levels; subassembly children are named like "drive_module-1/gearmotor-1"
    comps = {get0(c, "Name2"): c for c in (doc.GetComponents(False) or [])}
    comps = {n: c for n, c in comps.items() if not n.startswith("drive_module") or "/" in n}
    boxes = {n: robot_box(list(c.GetBox(False, False))) for n, c in comps.items()}
    # Per-body boxes for top-down parts (identity transform): multi-body parts such as bumpers
    # (front + rear) must not be treated as one block spanning the robot.
    body_boxes = {}
    for n, c in comps.items():
        if "/" in n:
            body_boxes[n] = [boxes[n]]
            continue
        bodies = c.GetBodies3(0, VARIANT(pythoncom.VT_BYREF | pythoncom.VT_VARIANT, None)) or []
        body_boxes[n] = [robot_box(list(get0(b, "GetBodyBox"))) for b in bodies] or [boxes[n]]
    findings, checks = [], {}

    def check(name, ok, detail, severity="ISSUE"):
        checks[name] = {"ok": bool(ok), "detail": detail}
        if not ok:
            findings.append({"check": name, "severity": severity, "detail": detail})

    # 1 Envelope
    allx = [b["x"] for b in boxes.values()]
    ally = [b["y"] for b in boxes.values()]
    length = max(h for _, h in allx) - min(l for l, _ in allx)
    width = max(h for _, h in ally) - min(l for l, _ in ally)
    check("envelope_length", length <= REQ["max_length"], f"{length * 1000:.0f} mm (limit {REQ['max_length'] * 1000:.0f})")
    check("envelope_width", width <= REQ["max_width"], f"{width * 1000:.0f} mm (limit {REQ['max_width'] * 1000:.0f})")

    # 2 Ground clearance: lowest non-wheel component
    low = {n: b["z"][0] for n, b in boxes.items() if "wheel" not in n.lower() and "drive_module" not in n}
    lowest = min(low, key=low.get)
    check("ground_clearance", low[lowest] >= REQ["min_ground_clearance"] - 1e-6,
          f"lowest chassis-mounted part {lowest} at {low[lowest] * 1000:.1f} mm (min {REQ['min_ground_clearance'] * 1000:.0f})")
    gm_low = min(b["z"][0] for n, b in boxes.items() if n.endswith("gearmotor-1"))
    check("gearmotor_ground_clearance", gm_low >= REQ["min_ground_clearance"],
          f"gearmotor underside {gm_low * 1000:.1f} mm above floor")

    # 3 Wheel symmetry and contact
    wheels = {n: b for n, b in boxes.items() if n.endswith("/wheel-1")}
    centres = sorted((round((b["x"][0] + b["x"][1]) / 2, 4), round((b["y"][0] + b["y"][1]) / 2, 4)) for b in wheels.values())
    exp = sorted((sx * L("wheelbase") / 2, sy * L("track_width") / 2) for sx in (1, -1) for sy in (1, -1))
    sym = all(abs(a[0] - e[0]) < 1e-4 and abs(a[1] - e[1]) < 1e-4 for a, e in zip(centres, exp))
    check("wheel_positions", sym and len(wheels) == 4, f"centres (x,y) {centres}")
    contact = [round(b["z"][0] * 1000, 2) for b in wheels.values()]
    check("wheels_on_floor", all(abs(z) < 0.05 for z in contact), f"wheel bottoms {contact} mm")

    # 4 Static interference
    stat = interferences(doc)
    check("static_interference", not stat,
          "; ".join(f"{' x '.join(c)}: {v:.0f} mm3" for c, v in stat) or "none")

    # 5 Left/right gearmotor tip gap (front and rear pairs)
    gms = {n: b for n, b in boxes.items() if n.endswith("gearmotor-1")}
    gaps = []
    for sx in (1, -1):
        pair = [b for b in gms.values() if (b["x"][0] + b["x"][1]) / 2 * sx > 0]
        if len(pair) == 2:
            left, right = sorted(pair, key=lambda b: -b["y"][0])
            gaps.append(left["y"][0] - right["y"][1])
    check("gearmotor_tip_gap", min(gaps) >= 0.008, f"L/R motor tip gaps {[round(g * 1000, 1) for g in gaps]} mm (want >= 8)",
          severity="WATCH")

    # 6 Mass and CG
    mp = get0(doc.Extension, "CreateMassProperty")
    cog = list(mp.CenterOfMass)
    cg = {"x": cog[0], "y": -cog[2], "z": cog[1]}
    budget = P()["budget_total_kg"]
    payload_spare = P()["masses_kg"]["payload_ballast"]
    check("mass_within_budget", mp.Mass + payload_spare <= budget,
          f"CAD empty {mp.Mass:.2f} kg + spare payload {payload_spare:.1f} kg = {mp.Mass + payload_spare:.2f} kg vs budget {budget:.2f} kg")
    check("cg_lateral_offset", abs(cg["y"]) < 0.01, f"CG y = {cg['y'] * 1000:.1f} mm", severity="WATCH")
    check("cg_longitudinal_offset", abs(cg["x"]) < 0.03, f"CG x = {cg['x'] * 1000:.1f} mm (empty robot)", severity="WATCH")

    # 7 LiDAR field of view: components cutting the scan plane (+-10 mm), and angular occlusion
    lb = boxes["lidar-1"]
    lx, ly = (lb["x"][0] + lb["x"][1]) / 2, (lb["y"][0] + lb["y"][1]) / 2
    zscan = L("ground_clearance") + L("chassis_height") + L("lidar_z_above_deck")
    occl = []
    for n, bl in body_boxes.items():
        for b in bl:
            if n == "lidar-1" or not (b["z"][0] - 0.01 <= zscan <= b["z"][1] + 0.01):
                continue
            cx, cy = (b["x"][0] + b["x"][1]) / 2, (b["y"][0] + b["y"][1]) / 2
            half = max(b["x"][1] - b["x"][0], b["y"][1] - b["y"][0]) / 2
            dist = math.hypot(cx - lx, cy - ly)
            if dist > half:
                ang = math.degrees(2 * math.asin(min(1.0, half / dist)))
                occl.append((n, round(math.degrees(math.atan2(cy - ly, cx - lx)), 1), round(ang, 1)))
    total = sum(a for _, _, a in occl)
    check("lidar_occlusion", total <= 15.0,
          f"scan plane z={zscan * 1000:.0f} mm; occluders (name, bearing deg, width deg): {occl}; total {total:.1f} deg",
          severity="WATCH")

    # 8 Battery removal path: battery slides out along +y through the left hatch
    bb, tub = boxes["battery_pack-1"], boxes["chassis_tub-1"]
    hatch_x = L("battery_envelope_x") / 2 + L("battery_hatch_clearance")
    hatch_z = (L("ground_clearance") + L("chassis_wall_thickness"),
               L("ground_clearance") + L("chassis_wall_thickness") + L("battery_hatch_height"))
    fits = abs(bb["x"][0]) <= hatch_x and abs(bb["x"][1]) <= hatch_x and bb["z"][1] <= hatch_z[1]
    # slide-out prism: battery x/z section, from the battery's left face to 50 mm outside the tub
    blockers = sorted({n for n, bl in body_boxes.items() if n not in ("battery_pack-1", "chassis_tub-1")
                       for b in bl
                       if b["y"][1] > bb["y"][0] and b["y"][0] < tub["y"][1] + 0.05
                       and b["x"][0] < bb["x"][1] and b["x"][1] > bb["x"][0]
                       and b["z"][0] < bb["z"][1] and b["z"][1] > bb["z"][0]})
    check("battery_removal_path", fits and not blockers,
          f"battery fits hatch: {fits}; components in the slide-out path: {blockers or 'none'}")

    # 9 Pan/tilt sweep (head + yoke rotate; tilt about SW Z through tilt axis, pan about SW Y)
    head, yoke = comps["sensor_head-1"], comps["tilt_yoke-1"]
    pan_z = L("ground_clearance") + L("chassis_height") + L("mast_height_above_deck")
    tilt_pivot = (L("mast_x"), pan_z + L("tilt_axis_above_pan"), 0.0)
    pan_pivot = (L("mast_x"), 0.0, 0.0)
    h0, y0 = head.Transform2, yoke.Transform2
    tilt_lo, tilt_hi = P()["tilt_range_deg"]
    pan_lo, pan_hi = P()["pan_range_deg"]
    sweep = []
    tilts = list(range(int(tilt_lo), int(tilt_hi) + 1, 15))
    poses = [(0, t) for t in tilts] + [(p, t) for p in (pan_lo, -90, 90, pan_hi) for t in (tilt_lo, tilt_hi)]
    for pan, tilt in poses:
        t_tilt = rot_transform(mu, "Z", math.radians(tilt), tilt_pivot)
        t_pan = rot_transform(mu, "Y", math.radians(pan), pan_pivot)
        head.Transform2 = h0.Multiply(t_tilt).Multiply(t_pan)
        yoke.Transform2 = y0.Multiply(t_pan)
        doc.ForceRebuild3(False)
        hits = [(c, round(v)) for c, v in interferences(doc) if any(("sensor_head" in x or "tilt_yoke" in x) for x in c)]
        if hits:
            sweep.append({"pan_deg": pan, "tilt_deg": tilt, "hits": hits})
    head.Transform2, yoke.Transform2 = h0, y0
    worst = max((sum(v for _, v in s["hits"]) for s in sweep), default=0)
    check("pan_tilt_sweep", not sweep,
          f"{len(poses)} poses checked; colliding poses: "
          + ("; ".join(f"pan {s['pan_deg']} tilt {s['tilt_deg']}: {s['hits']}" for s in sweep) or "none"))

    report = {"mass_kg_cad_empty": round(mp.Mass, 3), "cg_robot_m": {k: round(v, 4) for k, v in cg.items()},
              "checks": checks, "findings": findings}
    (ROOT / "cad" / "exports" / "audit_report.json").write_text(json.dumps(report, indent=2))
    md = ["# Stage 3 CAD audit (reported, not fixed)",
          "*Generated by `cad/scripts/audit_cad.py` from `cad/assemblies/rover.SLDASM`. Fixes require approval.*", "",
          "| Check | Result | Detail |", "|---|---|---|"]
    for name, c in checks.items():
        sev = next((f["severity"] for f in findings if f["check"] == name), "")
        md.append(f"| {name} | {'PASS' if c['ok'] else sev} | {c['detail']} |")
    (ROOT / "cad" / "exports" / "audit_report.md").write_text("\n".join(md) + "\n", encoding="utf-8")
    sw.CloseDoc(get0(doc, "GetTitle"))
    close_all_parts(sw)
    for name, c in checks.items():
        print(f"{'PASS ' if c['ok'] else 'FLAG '} {name}: {c['detail']}")


if __name__ == "__main__":
    main()
