"""Stage 3 mechanical audit of rover.SLDASM. REPORTS issues only; fixes need approval (CLAUDE.md rule 6).

Every numerical check is reported as measured | requirement | margin. Service-access findings are
reported, never auto-fixed. Writes cad/exports/audit_report.{json,md}.
Robot frame: x fwd, y left (= -SW Z), z up (= SW Y); origin on the floor under the wheelbase centre.
"""
import datetime as dt
import hashlib
import json
import math
import subprocess

import pythoncom
from win32com.client import VARIANT

from swlib import ASSEMBLIES, L, P, ROOT, close_all_parts, connect, get0, open_doc

REQ = {"max_width": 0.600, "max_length": 0.800, "min_ground_clearance": 0.060}   # requirements (R/A)
MIN_MOTOR_FLOOR_GAP = 0.003      # A: assembly/thermal-expansion allowance
MIN_MOTOR_TIP_GAP = 0.008        # A
MAX_LIDAR_OCCLUSION_DEG = 15.0   # A
MIN_PANTILT_CLEARANCE = 0.012    # target from Stage 3 closure brief (12-15 mm)


def robot_box(sw_box):
    x1, y1, z1, x2, y2, z2 = sw_box
    return {"x": (min(x1, x2), max(x1, x2)), "y": (min(-z1, -z2), max(-z1, -z2)), "z": (min(y1, y2), max(y1, y2))}


def rot_transform(mu, axis: str, angle: float, pivot):
    """Rotation about a SolidWorks axis through pivot. SolidWorks uses row vectors (p' = p.M + t)."""
    c, s = math.cos(angle), math.sin(angle)
    R = {"X": [[1, 0, 0], [0, c, -s], [0, s, c]], "Y": [[c, 0, s], [0, 1, 0], [-s, 0, c]],
         "Z": [[c, -s, 0], [s, c, 0], [0, 0, 1]]}[axis]
    t = [pivot[i] - sum(R[i][j] * pivot[j] for j in range(3)) for i in range(3)]
    data = [R[j][i] for i in range(3) for j in range(3)] + t + [1.0, 0.0, 0.0, 0.0]
    return mu.CreateTransform(VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_R8, data))


def interferences(doc):
    mgr = get0(doc, "InterferenceDetectionManager")
    mgr.TreatCoincidenceAsInterference = False
    mgr.TreatSubAssembliesAsComponents = False
    mgr.IncludeMultibodyPartInterferences = False
    res = get0(mgr, "GetInterferences") or []
    out = [([get0(c, "Name2") for c in (get0(i, "Components") or [])], get0(i, "Volume") * 1e9) for i in res]
    get0(mgr, "Done")
    return out


def git(*args):
    try:
        return subprocess.run(["git", *args], cwd=ROOT, capture_output=True, text=True, timeout=20).stdout.strip()
    except Exception:  # noqa: BLE001
        return ""


def angular_union(intervals):
    """Total width (deg) of a union of [centre, width] angular intervals."""
    segs = sorted((c - w / 2, c + w / 2) for c, w in intervals)
    total, cur = 0.0, None
    for a, b in segs:
        if cur is None or a > cur[1]:
            if cur:
                total += cur[1] - cur[0]
            cur = [a, b]
        else:
            cur[1] = max(cur[1], b)
    return total + (cur[1] - cur[0] if cur else 0.0)


def main():
    sw = connect()
    close_all_parts(sw)
    doc = open_doc(sw, ASSEMBLIES / "rover.SLDASM", 2)
    doc.ForceRebuild3(False)
    mu = get0(sw, "GetMathUtility")
    mu._FlagAsMethod("CreateTransform")
    comps = {get0(c, "Name2"): c for c in (doc.GetComponents(False) or [])}
    comps = {n: c for n, c in comps.items() if not n.startswith("drive_module") or "/" in n}
    boxes = {n: robot_box(list(c.GetBox(False, False))) for n, c in comps.items()}
    body_boxes = {}
    for n, c in comps.items():
        if "/" in n:
            body_boxes[n] = [boxes[n]]
            continue
        bodies = c.GetBodies3(0, VARIANT(pythoncom.VT_BYREF | pythoncom.VT_VARIANT, None)) or []
        body_boxes[n] = [robot_box(list(get0(b, "GetBodyBox"))) for b in bodies] or [boxes[n]]

    rows, service = [], []

    def check(name, measured, requirement, margin, ok, unit="mm", note="", severity="ISSUE"):
        rows.append({"check": name, "measured": measured, "requirement": requirement,
                     "margin": margin, "unit": unit, "result": "PASS" if ok else severity, "note": note})

    mm = lambda v: round(v * 1000, 1)   # noqa: E731

    # ---- envelope and clearances -----------------------------------------------------------
    xs = [b["x"] for b in boxes.values()]
    ys = [b["y"] for b in boxes.values()]
    zs = [b["z"] for b in boxes.values()]
    length = max(h for _, h in xs) - min(l for l, _ in xs)
    width = max(h for _, h in ys) - min(l for l, _ in ys)
    height = max(h for _, h in zs) - min(l for l, _ in zs)
    check("envelope length", mm(length), f"<= {mm(REQ['max_length'])}", mm(REQ["max_length"] - length), length <= REQ["max_length"])
    check("envelope width", mm(width), f"<= {mm(REQ['max_width'])}", mm(REQ["max_width"] - width), width <= REQ["max_width"])
    check("envelope height", mm(height), "info (no requirement)", "-", True)
    low = {n: b["z"][0] for n, b in boxes.items() if "/wheel-" not in n}
    lowest = min(low, key=low.get)
    gc_req = REQ["min_ground_clearance"]
    check("ground clearance (lowest non-wheel part)", mm(low[lowest]), f">= {mm(gc_req)}", mm(low[lowest] - gc_req),
          low[lowest] >= gc_req - 1e-6, note=lowest)
    floor_inner = L("ground_clearance") + L("chassis_wall_thickness")
    gm_low = min(b["z"][0] for n, b in boxes.items() if n.endswith("gearmotor-1"))
    check("gearmotor to chassis-floor gap", mm(gm_low - floor_inner), f">= {mm(MIN_MOTOR_FLOOR_GAP)}",
          mm(gm_low - floor_inner - MIN_MOTOR_FLOOR_GAP), gm_low - floor_inner >= MIN_MOTOR_FLOOR_GAP)

    # ---- wheels ------------------------------------------------------------------------------
    wheels = {n: b for n, b in boxes.items() if n.endswith("/wheel-1")}
    exp = {(sx, sy): (sx * L("wheelbase") / 2, sy * L("track_width") / 2) for sx in (1, -1) for sy in (1, -1)}
    dev = 0.0
    for b in wheels.values():
        cx, cy = (b["x"][0] + b["x"][1]) / 2, (b["y"][0] + b["y"][1]) / 2
        e = exp[(1 if cx > 0 else -1, 1 if cy > 0 else -1)]
        dev = max(dev, abs(cx - e[0]), abs(cy - e[1]))
    check("wheel centre position deviation", mm(dev), "<= 0.1", round(0.1 - mm(dev), 2), len(wheels) == 4 and dev <= 1e-4)
    contact = max(abs(b["z"][0]) for b in wheels.values())
    check("wheel contact (max |bottom z|)", mm(contact), "<= 0.05", round(0.05 - mm(contact), 3), contact <= 5e-5)

    # ---- interference, motor gaps --------------------------------------------------------------
    stat = interferences(doc)
    check("static interference (count)", len(stat), "0", -len(stat), not stat, unit="",
          note="; ".join(f"{' x '.join(c)}: {v:.0f} mm3" for c, v in stat))
    gms = {n: b for n, b in boxes.items() if n.endswith("gearmotor-1")}
    gaps = []
    for sx in (1, -1):
        pair = [b for b in gms.values() if (b["x"][0] + b["x"][1]) / 2 * sx > 0]
        if len(pair) == 2:
            left, right = sorted(pair, key=lambda b: -b["y"][0])
            gaps.append(left["y"][0] - right["y"][1])
    g = min(gaps)
    check("left/right gearmotor tip gap", mm(g), f">= {mm(MIN_MOTOR_TIP_GAP)}", mm(g - MIN_MOTOR_TIP_GAP), g >= MIN_MOTOR_TIP_GAP,
          severity="WATCH")

    # ---- mass and CG ----------------------------------------------------------------------------
    mp = get0(doc.Extension, "CreateMassProperty")
    cog = list(mp.CenterOfMass)
    cg = {"x": cog[0], "y": -cog[2], "z": cog[1]}
    budget, spare = P()["budget_total_kg"], P()["masses_kg"]["payload_ballast"]
    check("mass (CAD empty + 11 kg spare payload)", round(mp.Mass + spare, 2), f"<= {budget:.2f} (budget)",
          round(budget - mp.Mass - spare, 2), mp.Mass + spare <= budget, unit="kg")
    check("CG lateral offset |y|", mm(abs(cg["y"])), "<= 10", round(10 - mm(abs(cg["y"])), 1), abs(cg["y"]) <= 0.010, severity="WATCH")
    check("CG longitudinal offset |x| (empty)", mm(abs(cg["x"])), "<= 30", round(30 - mm(abs(cg["x"])), 1),
          abs(cg["x"]) <= 0.030, severity="WATCH")
    check("CG height (empty)", mm(cg["z"]), "info (Stage 1 est. 236 with payload)", "-", True)

    # ---- LiDAR field of view ----------------------------------------------------------------------
    lb = boxes["lidar-1"]
    lx, ly = (lb["x"][0] + lb["x"][1]) / 2, (lb["y"][0] + lb["y"][1]) / 2
    zscan = L("ground_clearance") + L("chassis_height") + L("lidar_z_above_deck")
    occl, intruders = [], []
    for n, bl in body_boxes.items():
        for b in bl:
            if n == "lidar-1" or not (b["z"][0] - 0.005 <= zscan <= b["z"][1] + 0.005):
                continue
            cx, cy = (b["x"][0] + b["x"][1]) / 2, (b["y"][0] + b["y"][1]) / 2
            half = max(b["x"][1] - b["x"][0], b["y"][1] - b["y"][0]) / 2
            dist = math.hypot(cx - lx, cy - ly)
            if dist <= half:
                continue
            w = math.degrees(2 * math.asin(min(1.0, half / dist)))
            brg = math.degrees(math.atan2(cy - ly, cx - lx)) % 360
            occl.append((brg, w))
            intruders.append(f"{n} @ {brg:.0f}deg ({w:.1f}deg)")
    total = angular_union(occl)
    check("LiDAR occluded sector (union)", round(total, 1), f"<= {MAX_LIDAR_OCCLUSION_DEG}",
          round(MAX_LIDAR_OCCLUSION_DEG - total, 1), total <= MAX_LIDAR_OCCLUSION_DEG, unit="deg",
          note="scan-plane intruders: " + ("; ".join(intruders) or "none"), severity="WATCH")

    # ---- battery removal path ---------------------------------------------------------------------
    bb, tub = boxes["battery_pack-1"], boxes["chassis_tub-1"]
    hatch_x = L("battery_envelope_x") / 2 + L("battery_hatch_clearance")
    hatch_top = floor_inner + L("battery_hatch_height")
    # the connector leaves with the battery; the hatch cover is removed first
    exempt = ("battery_pack-1", "chassis_tub-1", "battery_connector-1", "battery_hatch_cover-1")
    blockers = sorted({n for n, bl in body_boxes.items() if n not in exempt for b in bl
                       if b["y"][1] > bb["y"][0] and b["y"][0] < tub["y"][1] + 0.05
                       and b["x"][0] < bb["x"][1] and b["x"][1] > bb["x"][0]
                       and b["z"][0] < bb["z"][1] and b["z"][1] > bb["z"][0]})
    side_margin = min(hatch_x - abs(bb["x"][0]), hatch_x - abs(bb["x"][1]))
    check("battery slide-out: hatch side margin", mm(side_margin), ">= 0", mm(side_margin), side_margin >= 0)
    check("battery slide-out: hatch top margin", mm(hatch_top - bb["z"][1]), ">= 0", mm(hatch_top - bb["z"][1]),
          hatch_top >= bb["z"][1])
    check("battery slide-out: parts in path", len(blockers), "0", -len(blockers), not blockers, unit="",
          note=", ".join(blockers))

    # ---- pan/tilt sweep (interference) + clearance from the analytic sweep --------------------------
    head = comps["sensor_head-1"]
    pan_only = [comps[n] for n in ("tilt_yoke-1", "pan_rotor-1", "pt_cable-1") if n in comps]   # pan with the yoke
    moving = ("sensor_head", "tilt_yoke", "pan_rotor", "pt_cable")
    pan_z = L("ground_clearance") + L("chassis_height") + L("mast_height_above_deck")
    tilt_pivot = (L("mast_x"), pan_z + L("tilt_axis_above_pan"), 0.0)
    pan_pivot = (L("mast_x"), 0.0, 0.0)
    h0 = head.Transform2
    p0 = [c.Transform2 for c in pan_only]
    tlo, thi = P()["tilt_range_deg"]
    plo, phi = P()["pan_range_deg"]
    poses = [(0, t) for t in range(int(tlo), int(thi) + 1, 15)] + [(p, t) for p in (plo, -90, 90, phi) for t in (tlo, thi)]
    hits = []
    for pan, tilt in poses:
        t_tilt = rot_transform(mu, "Z", math.radians(tilt), tilt_pivot)
        t_pan = rot_transform(mu, "Y", math.radians(pan), pan_pivot)
        head.Transform2 = h0.Multiply(t_tilt).Multiply(t_pan)
        for c, t0 in zip(pan_only, p0):
            c.Transform2 = t0.Multiply(t_pan)
        doc.ForceRebuild3(False)
        h = [(c, round(v)) for c, v in interferences(doc) if any(m in x for x in c for m in moving)]
        if h:
            hits.append(f"pan {pan} tilt {tilt}: {h}")
    head.Transform2 = h0
    for c, t0 in zip(pan_only, p0):
        c.Transform2 = t0
    check(f"pan/tilt sweep collisions incl. harness (CAD, {len(poses)} poses)", len(hits), "0", -len(hits), not hits,
          unit="poses", note="; ".join(hits))
    pt_path = ROOT / "calculations" / "results" / "pantilt_clearance.json"
    if pt_path.exists():
        pt = json.loads(pt_path.read_text())
        built = pt["cases"]["as_built"]
        mc = built["min_head_to_structure_mm"]
        check("pan/tilt min swept clearance (analytic, 0.5deg steps)", mc, f">= {mm(MIN_PANTILT_CLEARANCE)} (target)",
              round(mc - mm(MIN_PANTILT_CLEARANCE), 1), mc >= mm(MIN_PANTILT_CLEARANCE), severity="WATCH",
              note=f"tolerance stack worst-case {pt['tolerance_stack']['worst_case_mm']} mm, RSS {pt['tolerance_stack']['rss_mm']} mm")
        r2 = built["sweep"]["R2_radial_port_under_plate_outside_arm"]["min_clearance_mm"]
        check("harness (route R2) min clearance to moving head", r2, ">= 5 (no pinch)", round(r2 - 5, 1), r2 >= 5)

    # ---- A1 access panel and C LiDAR bulkhead -----------------------------------------------------------
    if "access_panel-1" in boxes:
        ox0, ox1, oy = L("access_panel_opening_x_min"), L("access_panel_opening_x_max"), L("access_panel_opening_y")
        flange_edge = L("mast_x") + L("mast_tube_base_flange_diameter") / 2
        post_edge = L("lidar_x") - L("lidar_guard_post_radius") - L("lidar_guard_post_diameter") / 2
        check("A1 lid ligament: opening to mast flange", mm(ox0 - flange_edge), ">= 25.0", mm(ox0 - flange_edge - 0.025),
              ox0 - flange_edge >= 0.025 - 1e-6)
        check("A1 lid ligament: opening to guard post", mm(post_edge - ox1), ">= 12.0", mm(post_edge - ox1 - 0.012),
              post_edge - ox1 >= 0.012 - 1e-6)
        pb = boxes["access_panel-1"]
        check("A1 panel edge to guard post", mm(post_edge - pb["x"][1]), ">= 3.0", mm(post_edge - pb["x"][1] - 0.003),
              post_edge - pb["x"][1] >= 0.003)
        eb = boxes["electronics_box-1"]
        fx = max(0.0, min(ox1, eb["x"][1]) - max(ox0, eb["x"][0])) / (eb["x"][1] - eb["x"][0])
        fy = max(0.0, min(oy / 2, eb["y"][1]) - max(-oy / 2, eb["y"][0])) / (eb["y"][1] - eb["y"][0])
        check("A1 access window coverage of electronics box (plan)", round(100 * fx * fy, 1), ">= 60", round(100 * fx * fy - 60, 1),
              fx * fy >= 0.60, unit="%")
    if "lidar_bulkhead-1" in body_boxes:
        top = max(b["z"][1] for b in body_boxes["lidar_bulkhead-1"])
        check("C bulkhead plug top below LiDAR scan plane", mm(zscan - top), ">= 10.0", mm(zscan - top - 0.010),
              zscan - top >= 0.010)

    # ---- Stage 8 F3 / F4 (D-113, D-114) ----------------------------------------------------------------------
    if "mast_doubler-1" in boxes:
        db = boxes["mast_doubler-1"]
        frame_x0 = L("access_panel_opening_x_min") - L("access_panel_doubler_width")
        check("F4 doubler to A1 doubler frame (x gap)", mm(frame_x0 - db["x"][1]), ">= 3.0",
              mm(frame_x0 - db["x"][1] - 0.003), frame_x0 - db["x"][1] >= 0.003)
        wall_in = L("chassis_width") / 2 - L("chassis_wall_thickness")
        check("F4 doubler to tub side wall", mm(wall_in - db["y"][1]), ">= 5.0", mm(wall_in - db["y"][1] - 0.005),
              wall_in - db["y"][1] >= 0.005)
        end_in = L("chassis_length") / 2 - L("chassis_wall_thickness")
        check("F4 doubler to tub rear wall", mm(db["x"][0] + end_in), ">= 5.0", mm(db["x"][0] + end_in - 0.005),
              db["x"][0] + end_in >= 0.005)
        bolt_y, bolt_r = L("chassis_width") / 2 - 0.012, 0.00275          # lid edge M5 clearance holes (build_chassis.lid)
        check("F4 doubler to lid edge bolt holes", mm(bolt_y - bolt_r - db["y"][1]), ">= 3.0",
              mm(bolt_y - bolt_r - db["y"][1] - 0.003), bolt_y - bolt_r - db["y"][1] >= 0.003)
        gland_gap = L("mast_doubler_hole_diameter") / 2 - L("cable_gland_diameter") / 2
        check("F4 doubler hole to harness gland (radial)", mm(gland_gap), ">= 2.0", mm(gland_gap - 0.002),
              gland_gap >= 0.002)
        eb = boxes["electronics_box-1"]
        check("F4 doubler to electronics box (vertical)", mm(db["z"][0] - eb["z"][1]), ">= 10.0",
              mm(db["z"][0] - eb["z"][1] - 0.010), db["z"][0] - eb["z"][1] >= 0.010)
    rc, clr = L("battery_hatch_corner_radius"), L("battery_hatch_clearance")
    corner = rc - 2 ** 0.5 * max(0.0, rc - clr) if rc >= clr else clr       # battery corner to the hatch corner arc
    check("F3 hatch corner radius: battery clearance at the corners", mm(min(corner, clr)), ">= 5.0",
          mm(min(corner, clr) - 0.005), min(corner, clr) >= 0.005)
    fit = L("bearing_bore_chamfer") - L("bearing_housing_boss_fillet_radius")
    check("F3 bore chamfer clears the housing boss fillet", mm(fit), ">= 0.0", mm(fit), fit >= 0.0)
    # ---- Stage 8 D-116: 6202 moved outboard (support span), A1 opening corner radius ------------------------------
    land = L("bearing_seat_offset") + L("bearing_housing_flange_thickness")      # housing bore outboard of the bearing
    check("D-116 housing bore outboard of the 6202 (retaining-ring land)", mm(land), ">= 2.0", mm(land - 0.002),
          land >= 0.002)
    inb = L("bearing_housing_boss_length") - L("bearing_seat_offset") - L("bearing_width")
    check("D-116 6202 inside the housing: inboard face to boss end", mm(inb), ">= 0.0", mm(inb), inb >= 0.0)
    ra, ov = L("access_panel_opening_corner_radius"), L("access_panel_overlap_post_side")
    check("D-116 A1 opening corner radius within the panel overlap", mm(ra), f"<= {mm(ov)}", mm(ov - ra), ra <= ov)

    # ---- service access (report only) ----------------------------------------------------------------
    lid_top = L("ground_clearance") + L("chassis_height") + L("lid_thickness")
    on_lid = sorted(n for n, b in boxes.items() if abs(b["z"][0] - lid_top) < 0.002 and "/" not in n)
    service.append({"item": "battery", "status": "OK" if not blockers else "ISSUE",
                    "finding": f"slides out through the left hatch; parts in path: {blockers or 'none'}; hatch cover not yet modelled"})
    conn = boxes.get("battery_connector-1")
    reach = conn is not None and abs(conn["x"][0]) <= hatch_x and abs(conn["x"][1]) <= hatch_x and conn["z"][1] <= hatch_top
    service.append({"item": "battery connector", "status": "OK" if reach else "ISSUE",
                    "finding": (f"on the battery's hatch-side face, inside the hatch window ({mm(2 * hatch_x)} x "
                                f"{mm(L('battery_hatch_height'))} mm); {mm(tub['y'][1] - conn['y'][1]) if conn else '?'} mm "
                                "plug clearance to the wall opening") if conn else "not modelled"})
    service.append({"item": "battery hatch cover", "status": "OK" if "battery_hatch_cover-1" in boxes else "PROVISION",
                    "finding": "2 mm cover + 1 mm EPDM gasket, 6x captive M4 (2 top, 2 per side); bottom edge has only the "
                               "2.5 mm floor strip, so sealing there relies on gasket compression from the side screws"})
    if "access_panel-1" in boxes:
        service.append({"item": "electronics enclosure", "status": "OK (A1)",
                        "finding": "8x captive M5 access panel between the mast flange and the LiDAR; boards, fuses, connectors and "
                                   "the compute unit reachable with the lid closed; whole-box replacement still needs the lid off"})
    else:
        service.append({"item": "electronics enclosure", "status": "ISSUE",
                        "finding": f"only reachable by removing the lid; the lid carries {on_lid}"})
    engagement = 0.020
    service.append({"item": "gearmotors (x4)", "status": "ACCEPTED (B0)",
                    "finding": f"axial withdrawal not possible (tip gap {mm(g)} mm < {mm(engagement)} mm engagement) by design; "
                               "procedure docs/procedures/gearmotor_replacement.md: wheel -> circlip -> shaft out -> unbolt -> lift (lid off)"})
    service.append({"item": "pan/tilt actuators", "status": "OK",
                    "finding": "external at the mast top; head and yoke come off from above without opening the chassis"})
    if "lidar_bulkhead-1" in boxes:
        service.append({"item": "LiDAR", "status": "OK (C)",
                        "finding": "unplug the right-angle M12 at the lid bulkhead, remove the guard-post screw and 3 riser screws, "
                                   "lift off; lid stays closed; the open cable hole is replaced by an IP67 bulkhead"})
    else:
        service.append({"item": "LiDAR", "status": "ISSUE",
                        "finding": "cable passes through a lid hole, so disconnecting it needs the lid off"})
    service.append({"item": "camera mounts", "status": "OK",
                    "finding": "3 mm rear service cover on the head, 4x M3; included in the pan/tilt sweep"})

    # ---- metadata + output ------------------------------------------------------------------------
    script = ROOT / "cad" / "scripts" / "audit_cad.py"
    meta = {
        "params_version": P()["version"],
        "git_commit": git("rev-parse", "HEAD"), "git_dirty": bool(git("status", "--porcelain")),
        "audit_script_sha256_12": hashlib.sha256(script.read_bytes()).hexdigest()[:12],
        "audit_script_last_commit": git("log", "-1", "--format=%h", "--", "cad/scripts/audit_cad.py"),
        "solidworks_version": get0(sw, "RevisionNumber"),
        "timestamp": dt.datetime.now().astimezone().isoformat(timespec="seconds"),
    }
    report = {"meta": meta, "mass_kg_cad_empty": round(mp.Mass, 3), "cg_robot_m": {k: round(v, 4) for k, v in cg.items()},
              "checks": rows, "service_access": service}
    (ROOT / "cad" / "exports" / "audit_report.json").write_text(json.dumps(report, indent=2))
    md = ["# Stage 3 CAD audit (reported, not fixed)", "",
          "| Item | Value |", "|---|---|", *[f"| {k} | {v} |" for k, v in meta.items()], "",
          "## Checks", "", "| Check | Measured | Requirement | Margin | Unit | Result | Note |", "|---|---|---|---|---|---|---|"]
    md += [f"| {r['check']} | {r['measured']} | {r['requirement']} | {r['margin']} | {r['unit']} | {r['result']} | {r['note']} |"
           for r in rows]
    md += ["", "## Service access (report only, nothing changed)", "", "| Item | Status | Finding |", "|---|---|---|"]
    md += [f"| {s['item']} | {s['status']} | {s['finding']} |" for s in service]
    (ROOT / "cad" / "exports" / "audit_report.md").write_text("\n".join(md) + "\n", encoding="utf-8")
    sw.CloseDoc(get0(doc, "GetTitle"))
    close_all_parts(sw)
    for r in rows:
        print(f"{r['result']:5s} {r['check']}: {r['measured']} {r['unit']} (req {r['requirement']}, margin {r['margin']})")
    for s in service:
        print(f"SVC {s['status']:9s} {s['item']}")


if __name__ == "__main__":
    main()
