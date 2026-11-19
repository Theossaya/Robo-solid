"""Stage 8 static studies (D-108) on the FEA models of fea_models.py; loads from calculations/structures.py.

chassis  fixed at the four bearing seats (housing bores); touching bodies bonded (the lid-to-rim, mast-flange-to-lid
         and doubler-to-lid joints stand in for bolted joints and are stiffer than bolts). Cases:
           LC1 / LC2  acceleration field on every body (n_z g down plus the horizontal factor: LC1 forward = inertia
                      while braking at the tyre limit, LC2 sideways skid) and every remote mass at its CG
           G1         1 g down only (static sag, for camera pointing offsets)
           KX / KY    100 N on the head mass alone, robot +x / +y (stiffness for the frequency estimate)
         Outputs per run: peak von Mises per body, tub seams, mast read-out section (von Mises and the axial stress
         SY split into bending and axial parts), weld hot-spot sections when the model has them, displacement and
         rotation of the mast top and base (absolute and relative to the tub frame), reaction at each bearing seat.
housing  LC3: bearing load on the bore, gearbox reaction on the boss end face (overhung-shaft split), stall reaction
         torque about the axle. Supported by a patch of tub wall fixed at its rim when the model has one (rev1),
         else by fixing the flange face that bears on the wall (rev0).
Solver material: one per model (fea_models.set_solver_material: 5052-H32 for the chassis model, whose 6061 parts differ
by < 1.5 % in E, nu and density). Each body's stress is checked against its CAD material's yield (tub, lid, doubler
5052-H32; mast and housings 6061-T6 since D-111) and against the design allowables (fea.allowables_mpa, welded where
welded).
Run: powershell -File cad/scripts/run_sw.ps1 fea_studies.py chassis|housing CASE@MM ... [ctl=region:mm,...] [tag=NAME]
     e.g. fea_studies.py chassis LC1@4.5 LC2@4.5 G1@6 KX@6 KY@6 tag=rev0x
Writes results/stage8/fea_<model>[_<tag>].json.
"""
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from calculations import structures  # noqa: E402
from calculations.params import load, val  # noqa: E402
from fea_lib import (FEA_MODELS, RESULTS, Study, bodies_by_name, face_at, fresh_solidworks, front_plane,  # noqa: E402
                     is_cylinder, is_plane, simulation)
from swlib import L, get0, open_doc  # noqa: E402

CAD_MATERIAL = {"tub": "5052-H32", "lid": "5052-H32", "mast": "6061-T6 (SS)", "housing": "6061-T6 (SS)",
                "wall": "5052-H32"}
CAD_YIELD = {"5052-H32": 195e6, "6061-T6 (SS)": 275e6}           # SolidWorks library values
INTENDED = {"tub": ("5052-H32", False), "lid": ("5052-H32", False), "mast_doubler": ("5052-H32", False),
            "mast_tube": ("6061-T6", True), "mast_flange": ("6061-T6", True), "mast_weld": ("6061-T6", True),
            "mast_hs": ("6061-T6", True), "mast_mid": ("6061-T6", False), "mast_upper": ("6061-T6", False),
            "housing": ("6061-T6", False), "wall": ("5052-H32", False)}   # (material, welded)
R_BORE = L("bearing_od") / 2
SOLVER_MATERIAL = {"chassis": "5052-H32", "housing": "6061-T6 (SS)"}   # part material of each FEA model (fea_models)
K_FORCE = 100.0                                                         # N, stiffness probe on the head (KX, KY)


def family(name):
    """Material family of a body name: tub, lid, mast*, housing*, wall*; mast_doubler is a lid-side 5052 plate."""
    if name == "mast_doubler":
        return "lid"
    return name.split("_")[0]


def intended(name):
    key = next((k for k in INTENDED if name == k or name.startswith(k + "_")), None)
    return INTENDED[key or family(name)]


def check_materials(st, model):
    """Every body solves with the model's part material (fea_models.set_solver_material); read back where the API
    allows it (GetSolidBodyMaterial throws on some bodies)."""
    want, out = SOLVER_MATERIAL[model], {}
    for sname, b in st.solid_bodies().items():
        bname = sname[sname.find("(") + 1:sname.rfind(")")] if "(" in sname else sname   # "SolidBody 3(tub)"
        if family(bname) not in CAD_MATERIAL:
            raise RuntimeError(f"study body {sname} is not a structural body")
        try:
            got = Study.material_name(b)
        except Exception:                      # noqa: BLE001  COM server exception
            got = None
        if got is not None and got != want:
            raise RuntimeError(f"body {bname}: solver material {got!r}, expected {want!r}")
        out[bname] = got or f"{want} (part material; not readable through the API)"
    return out


def geometry():
    gc, ch, lt = L("ground_clearance"), L("chassis_height"), L("lid_thickness")
    deck = gc + ch
    prm = load()
    g = {"deck": deck, "lid_top": deck + lt, "pan": deck + L("mast_height_above_deck"), "mx": L("mast_x"),
         "ft": L("mast_tube_base_flange_thickness"), "r_tube": L("mast_tube_od") / 2 - L("mast_tube_wall") / 2,
         "r_base": (L("mast_tube_od") / 2 + L("mast_tube_base_flange_diameter") / 2) / 2,
         "hx": L("chassis_length") / 2 - L("chassis_wall_thickness") / 2,
         "hy": L("chassis_width") / 2 - L("chassis_wall_thickness") / 2,
         "floor": gc + L("chassis_wall_thickness"), "wall_t": L("mast_tube_wall"),
         "weld_leg": L("mast_tube_weld_leg") if "mast_tube_weld_leg" in structures_lengths() else 0.0}
    g["z_ft"] = g["lid_top"] + g["ft"]
    g["z_sec"] = g["z_ft"] + prm["fea"]["mast_readout_above_weld"]
    g["z_toe"] = g["z_ft"] + g["weld_leg"]
    return g


def structures_lengths():
    from swlib import P
    return P()["lengths_m"]


def faces_of(doc, name):
    b = bodies_by_name(doc).get(name)
    return list(b.GetFaces() or []) if b is not None else []


def seat_faces(doc):
    """Faces the remote masses act on and read-out faces (SW coords)."""
    b, g = bodies_by_name(doc), geometry()
    upper = "mast_upper"
    below_sec = "mast_mid" if "mast_mid" in b else "mast_tube"
    out = {"mast_top": face_at(doc, (g["mx"] + g["r_tube"], g["pan"], 0.0), prefer=is_plane, body=b[upper]),
           "mast_section": face_at(doc, (g["mx"] + g["r_tube"], g["z_sec"], 0.0), prefer=is_plane, body=b[below_sec]),
           "deck": face_at(doc, (0.25, g["lid_top"], -0.17), prefer=is_plane, body=b["lid"]),
           "floor": face_at(doc, (0.0, g["floor"], 0.0), prefer=is_plane, body=b["tub"])}
    if "mast_hs" in b:                       # IIW hot-spot read-out sections 0.4 t and 1.0 t above the weld toe
        t = g["wall_t"]
        out["hs04"] = face_at(doc, (g["mx"] + g["r_tube"], g["z_toe"] + 0.4 * t, 0.0), prefer=is_plane, body=b["mast_tube"])
        out["hs10"] = face_at(doc, (g["mx"] + g["r_tube"], g["z_toe"] + 1.0 * t, 0.0), prefer=is_plane, body=b["mast_hs"])
    return out


def seam_edges(doc):
    """The tub's box corner lines (outer and inner: wall-wall and wall-floor), all taken as welded seams."""
    t, gc = L("chassis_wall_thickness"), L("ground_clearance")
    hx, hy = L("chassis_length") / 2, L("chassis_width") / 2
    sets = ([(0, hx), (0, -hx), (1, hy), (1, -hy), (2, gc)],
            [(0, hx - t), (0, -(hx - t)), (1, hy - t), (1, -(hy - t)), (2, gc + t)])
    out = []
    for e in bodies_by_name(doc)["tub"].GetEdges() or []:
        try:
            ends = [get0(get0(e, v), "GetPoint") for v in ("GetStartVertex", "GetEndVertex")]
        except (TypeError, AttributeError):
            continue                                  # closed edges (bores) have no vertices
        rob = [(p[0], -p[2], p[1]) for p in ends]     # SW -> robot
        for planes in sets:
            if sum(all(abs(r[ax] - v) < 1e-5 for r in rob) for ax, v in planes) >= 2:
                out.append(e)
                break
    return out


def robot_box(f):
    x0, y0, z0, x1, y1, z1 = get0(f, "GetBox")
    return (min(x0, x1), max(x0, x1)), (-max(z0, z1), -min(z0, z1)), (min(y0, y1), max(y0, y1))


def control_regions(doc):
    """Faces for local mesh refinement: the mast base (flange, weld, root and hot-spot segments, doubler), the battery
    hatch cut-out (left wall), and the lid's holes and opening (small faces; not the two plate faces or the rim)."""
    b = bodies_by_name(doc)
    mast_base = [f for n in b if n in ("mast_flange", "mast_weld", "mast_tube", "mast_hs") for f in faces_of(doc, n)]
    # doubler: its perimeter, corner and hole faces only (refining the two 210 x 330 mm plate faces would refine the
    # whole plate); the perimeter faces also refine the lid along the doubler edge, where the stiffness step is
    if "mast_doubler" in b:
        mast_base += [f for f in faces_of(doc, "mast_doubler")
                      if not (lambda bx: bx[0][1] - bx[0][0] > 0.1 and bx[1][1] - bx[1][0] > 0.1)(robot_box(f))]
    hatch_x = (L("battery_envelope_x") + 2 * L("battery_hatch_clearance")) / 2 + 0.02
    hatch = []
    for f in faces_of(doc, "tub"):
        (x0, x1), (y0, y1), _ = robot_box(f)
        if y0 > L("chassis_width") / 2 - L("chassis_wall_thickness") - 1e-4 and -hatch_x < x0 and x1 < hatch_x:
            hatch.append(f)
    lid = [f for f in faces_of(doc, "lid") if (lambda bx: bx[0][1] - bx[0][0] < 0.3 and bx[1][1] - bx[1][0] < 0.3)(robot_box(f))]
    return {"mast_base": mast_base, "hatch": hatch, "lid": lid}


def sw_point(robot_xyz):
    x, y, z = robot_xyz
    return (x, z, -y)


def robot_vec(sw):
    return (sw[0], -sw[2], sw[1])


def probe_points():
    g = geometry()
    mx, rt, rb = g["mx"], g["r_tube"], g["r_base"]
    return {"top+x": (mx + rt, 0.0, g["pan"]), "top-x": (mx - rt, 0.0, g["pan"]),
            "top+y": (mx, rt, g["pan"]), "top-y": (mx, -rt, g["pan"]),
            "base+x": (mx + rb, 0.0, g["z_ft"]), "base-x": (mx - rb, 0.0, g["z_ft"]),
            "base+y": (mx, rb, g["z_ft"]), "base-y": (mx, -rb, g["z_ft"]),
            "rim+y": (mx, g["hy"], g["deck"]), "rim-y": (mx, -g["hy"], g["deck"]),
            "rim_front": (g["hx"], 0.0, g["deck"]), "rim_rear": (-g["hx"], 0.0, g["deck"])}


def kinematics(res):
    """Mast top (pan axis plane) and base (flange top) translation and rotation, robot axes: absolute (relative to the
    fixed bearing seats) and relative to the tub frame at the mast (rim points). roll = about x, pitch = about y."""
    import math
    g, pts = geometry(), probe_points()
    names = list(pts)
    u = {n: robot_vec(d) for n, d in zip(names, Study.displacement_at(res, [sw_point(pts[n]) for n in names]))}

    def mean(ks):
        return [sum(u[k][i] for k in ks) / len(ks) for i in range(3)]

    def rot(prefix, r):
        return {"roll": (u[prefix + "+y"][2] - u[prefix + "-y"][2]) / (2 * r),
                "pitch": -(u[prefix + "+x"][2] - u[prefix + "-x"][2]) / (2 * r)}

    top, base = mean(["top+x", "top-x", "top+y", "top-y"]), mean(["base+x", "base-x", "base+y", "base-y"])
    rt, rb = rot("top", g["r_tube"]), rot("base", g["r_base"])
    ref = mean(["rim+y", "rim-y"])
    tub = {"roll": (u["rim+y"][2] - u["rim-y"][2]) / (2 * g["hy"]),
           "pitch": -(u["rim_front"][2] - u["rim_rear"][2]) / (2 * g["hx"])}
    h = g["pan"] - g["deck"]
    rel_top = [top[0] - ref[0] - tub["pitch"] * h, top[1] - ref[1] + tub["roll"] * h, top[2] - ref[2]]
    deg = math.degrees
    mm = lambda v: [round(c * 1e3, 4) for c in v]  # noqa: E731
    return {"points_mm": {k: mm(v) for k, v in u.items()},
            "top_translation_mm": mm(top), "base_translation_mm": mm(base), "tub_ref_translation_mm": mm(ref),
            "top_rotation_deg": {k: round(deg(v), 5) for k, v in rt.items()},
            "base_rotation_deg": {k: round(deg(v), 5) for k, v in rb.items()},
            "tub_rotation_deg": {k: round(deg(v), 5) for k, v in tub.items()},
            "top_rel_tub_translation_mm": mm(rel_top),
            "top_rel_tub_rotation_deg": {k: round(deg(rt[k] - tub[k]), 5) for k in rt},
            "base_rel_tub_rotation_deg": {k: round(deg(rb[k] - tub[k]), 5) for k in rb},
            "tube_bending_rotation_deg": {k: round(deg(rt[k] - rb[k]), 5) for k in rt}}


def per_body_stress(res, doc, names):
    out = {}
    bodies = bodies_by_name(doc)
    for n in names:
        fs = list(bodies[n].GetFaces() or [])
        vals = Study.von_mises_on(res, fs)
        per_face = []
        for f in fs:
            v = Study.von_mises_on(res, [f])
            if v:
                per_face.append((max(v.values()), [round(c, 4) for c in get0(f, "GetBox")]))
        per_face.sort(key=lambda t: -t[0])
        out[n] = {"max_von_mises_pa": max(vals.values()), "nodes": len(vals),
                  "top_faces": [{"max_pa": s, "bbox_sw_m": bb} for s, bb in per_face[:3]]}
    return out


def section(res, face):
    """Read-out section of the tube: von Mises max and the axial stress SY (tube axis = SW Y): bending = half the
    range, axial = mean of the extremes."""
    sy = Study.stress_on(res, [face], 1)
    vm = Study.von_mises_on(res, [face])
    hi, lo = max(sy.values()), min(sy.values())
    return {"von_mises_max_pa": max(vm.values()), "sy_max_pa": hi, "sy_min_pa": lo,
            "bending_pa": (hi - lo) / 2, "axial_pa": (hi + lo) / 2, "nodes": len(sy)}


def factors(prm, stresses):
    out = {}
    for n, s in stresses.items():
        fam = family(n)
        if fam not in CAD_MATERIAL:
            continue
        mat, welded = intended(n)
        cad = CAD_MATERIAL["lid" if n == "mast_doubler" else fam]
        out[n] = {"cad_material": cad, "fos_cad_material": CAD_YIELD[cad] / s["max_von_mises_pa"],
                  "intended": f"{mat}{' welded' if welded else ''}",
                  "fos_intended": structures.allowable(prm, mat, welded) / s["max_von_mises_pa"]}
    return out


def parse_args(argv):
    runs, ctl, tag = [], {}, None
    for a in argv:
        if a.startswith("ctl="):
            ctl = {k: float(v) for k, v in (kv.split(":") for kv in a[4:].split(",") if kv)}
        elif a.startswith("tag="):
            tag = a[4:]
        elif "@" in a:
            c, s = a.split("@")
            runs.append((c, float(s)))
    return runs, ctl, tag


def chassis(sw, cw, prm, hc, runs, ctl):
    plan = json.loads((FEA_MODELS / "fea_models.json").read_text())["chassis"]
    doc = open_doc(sw, FEA_MODELS / "chassis_fea.SLDPRT")
    g = val(prm["environment"], "gravity")
    n_z = hc["vertical_factor"]["n_z"]
    cases = {"LC1": {"accel": (prm["fea"]["horizontal_accel_g"] * g, -n_z * g, 0.0)},
             "LC2": {"accel": (0.0, -n_z * g, -prm["fea"]["lateral_accel_g"] * g)},     # robot +y = SW -Z
             "G1": {"accel": (0.0, -g, 0.0)},
             "KX": {"head_force": (K_FORCE, 0.0, 0.0)},
             "KY": {"head_force": (0.0, 0.0, -K_FORCE)}}
    bodies = bodies_by_name(doc)
    seat_by_wheel = {}
    for tag, sx, sy in (("FL", 1, 1), ("FR", 1, -1), ("RL", -1, 1), ("RR", -1, -1)):
        z = -sy * (L("track_width") / 2 - 0.06)                                 # module z = 60 mm, inside the bore
        seat_by_wheel[tag] = face_at(doc, (sx * L("wheelbase") / 2, L("wheel_radius") + R_BORE, z),
                                     prefer=is_cylinder, body=bodies[f"housing_{tag}"])
    names = [n for n in bodies if family(n) in CAD_MATERIAL]
    seats = {"bearing": list(seat_by_wheel.values()), **seat_faces(doc)}
    seams_tub = seam_edges(doc)
    regions = control_regions(doc) if ctl else {}
    out_runs = []
    for lc, size in runs:
        t0 = time.time()
        cd = cases[lc]
        st = Study(cw, f"chassis_{lc}_{size:g}mm".replace(".", "p"))   # no "." in study names
        mats = check_materials(st, "chassis")
        st.fix(seats["bearing"], "bearing seats")
        if "accel" in cd:
            st.gravity(front_plane(doc), cd["accel"], lc)               # inertia of the structural bodies themselves
            for mname, rmass in plan["remote_masses"].items():         # inertia of everything else, at its CG
                st.remote_load([seats[rmass["seat"]]], sw_point(rmass["cg_robot_m"]),
                               force=tuple(rmass["mass_kg"] * a for a in cd["accel"]), rigid=rmass["rigid"],
                               label=mname)
        else:
            head = plan["remote_masses"]["head"]
            st.remote_load([seats["mast_top"]], sw_point(head["cg_robot_m"]), force=cd["head_force"], rigid=True,
                           label="stiffness probe")
        for region, mm in ctl.items():
            st.mesh_control(regions[region], mm / 1e3, label=region)
        mesh = st.mesh(size / 1e3)
        res = st.run()
        stresses = per_body_stress(res, doc, names)
        seam = Study.von_mises_on(res, seams_tub)
        reac = Study.reactions_by_group(res, {k: [f] for k, f in seat_by_wheel.items()})
        r = {"case": lc, "load": cd, "mesh": mesh, "mesh_controls_mm": ctl, "materials": mats, "study_log": st.log,
             "tub_seam_max_pa": max(seam.values()), "tub_seam_edges": len(seams_tub),
             "fos_tub_seam_welded": structures.allowable(prm, "5052-H32", True) / max(seam.values()),
             "mast_section": section(res, seats["mast_section"]),
             "peak": Study.peak_von_mises(res), "max_displacement_m": Study.peak_displacement(res)["max_m"],
             "kinematics": kinematics(res),
             "reaction_sum_sw_n": Study.reactions(res),
             "seat_reactions_robot_n": {k: list(robot_vec(v)) for k, v in reac.items()},
             "bodies": stresses, "factors_of_safety": factors(prm, stresses), "wall_s": None}
        if "hs04" in seats:
            hs = {k: section(res, seats[k]) for k in ("hs04", "hs10")}
            # IIW type "a" hot spot, surface stress normal to the toe (SY), linear extrapolation from 0.4 t and 1.0 t
            hs["hot_spot_sy_pa"] = 1.67 * hs["hs04"]["sy_max_pa"] - 0.67 * hs["hs10"]["sy_max_pa"]
            hs["hot_spot_von_mises_pa"] = 1.67 * hs["hs04"]["von_mises_max_pa"] - 0.67 * hs["hs10"]["von_mises_max_pa"]
            r["weld_hot_spot"] = hs
        r["wall_s"] = round(time.time() - t0, 1)
        out_runs.append(r)
        save_partial("chassis", out_runs)
        kin = r["kinematics"]
        print(lc, size, "mm:", {n: round(s["max_von_mises_pa"] / 1e6, 2) for n, s in stresses.items()},
              "seam", round(r["tub_seam_max_pa"] / 1e6, 2), "section", round(r["mast_section"]["von_mises_max_pa"] / 1e6, 3),
              "top rel", kin["top_rel_tub_translation_mm"], kin["top_rel_tub_rotation_deg"], flush=True)
    total_kg = sum(rm["mass_kg"] for rm in plan["remote_masses"].values())
    return {"model": plan["file"], "bodies": sorted(bodies), "remote_masses": plan["remote_masses"],
            "remote_mass_total_kg": total_kg, "mass_assumptions": plan["mass_assumptions"],
            "probe_points_robot_m": probe_points(), "control_region_faces": {k: len(v) for k, v in regions.items()},
            "runs": out_runs}


def housing(sw, cw, prm, hc, runs, ctl):
    doc = open_doc(sw, FEA_MODELS / "housing_fea.SLDPRT")
    dr = hc["drive"]
    z = dr["z_m"]
    bodies = bodies_by_name(doc)
    b = bodies["housing"]
    bore = face_at(doc, (0.0, R_BORE, (z["wall"] + z["boss_end"]) / 2), prefer=is_cylinder, body=b)
    end_r = (R_BORE + L("bearing_housing_boss_diameter") / 2) / 2
    boss_end = face_at(doc, (0.0, end_r, z["boss_end"]), prefer=is_plane, body=b)
    if "wall_patch" in bodies:
        r_patch = json.loads((FEA_MODELS / "fea_models.json").read_text())["housing"]["wall_patch_radius_m"]
        support = [face_at(doc, (0.0, r_patch, z["wall"] + L("chassis_wall_thickness") / 2), prefer=is_cylinder,
                           body=bodies["wall_patch"])]
        support_label = "tub wall patch, outer rim fixed"
    else:
        flange_r = (L("bearing_housing_boss_diameter") / 2 + L("bearing_housing_flange_diameter") / 2) / 2
        support = [face_at(doc, (0.0, flange_r, z["wall"]), prefer=is_plane, body=b)]
        support_label = "flange face on the tub wall fixed"
    names = list(bodies)
    out_runs = []
    for lc, size in runs:
        st = Study(cw, f"housing_{lc}_{size:g}mm".replace(".", "p"))
        mats = check_materials(st, "housing")
        st.fix(support, support_label)
        st.face_force([bore], front_plane(doc), (0.0, dr["bearing_load_n"], 0.0), "bearing")
        st.face_force([boss_end], front_plane(doc), (0.0, -dr["gearbox_output_radial_n"], 0.0), "gearbox reaction")
        st.torque([boss_end], bore, dr["reaction_torque_nm"], "stall reaction")
        if "housing" in ctl:
            st.mesh_control(list(b.GetFaces()), ctl["housing"] / 1e3, label="housing")
        mesh = st.mesh(size / 1e3)
        res = st.run()
        stresses = per_body_stress(res, doc, names)
        out_runs.append({"case": lc, "support": support_label, "mesh": mesh, "mesh_controls_mm": ctl,
                         "materials": mats, "peak": Study.peak_von_mises(res),
                         "max_displacement_m": Study.peak_displacement(res)["max_m"],
                         "reaction_sum_sw_n": Study.reactions(res), "bodies": stresses,
                         "factors_of_safety": factors(prm, stresses)})
        print(lc, size, "mm:", {n: round(s["max_von_mises_pa"] / 1e6, 2) for n, s in stresses.items()}, flush=True)
    return {"model": "cad/fea/housing_fea.SLDPRT", "bodies": names,
            "loads": {"bearing_n": dr["bearing_load_n"], "gearbox_reaction_n": dr["gearbox_output_radial_n"],
                      "torque_nm": dr["reaction_torque_nm"]}, "runs": out_runs}


def save_partial(which, runs):
    """Runs so far, so a later failure does not lose them (the full file is written at the end)."""
    RESULTS.mkdir(parents=True, exist_ok=True)
    (RESULTS / f"fea_{which}_partial.json").write_text(json.dumps(runs, indent=2), newline="\n")


def main():
    which = sys.argv[1] if len(sys.argv) > 1 else "chassis"
    runs, ctl, tag = parse_args(sys.argv[2:])
    if not runs:
        runs = ([("LC1", 8.0), ("LC1", 6.0), ("LC1", 4.5), ("LC2", 4.5)] if which == "chassis"
                else [("LC3", 3.0), ("LC3", 2.0), ("LC3", 1.4)])
    prm = load()
    hc = structures.run(prm)
    sw = fresh_solidworks()
    cw = simulation(sw)
    out = {"date": time.strftime("%Y-%m-%d"), "load_source": "calculations/structures.py (results/stage8/hand_calcs.json)",
           "n_z": hc["vertical_factor"]["n_z"]}
    out.update((chassis if which == "chassis" else housing)(sw, cw, prm, hc, runs, ctl))
    RESULTS.mkdir(parents=True, exist_ok=True)
    name = f"fea_{which}{'_' + tag if tag else ''}.json"
    (RESULTS / name).write_text(json.dumps(out, indent=2), newline="\n")
    (RESULTS / f"fea_{which}_partial.json").unlink(missing_ok=True)
    print("written", RESULTS / name)


if __name__ == "__main__":
    main()
