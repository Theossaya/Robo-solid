"""Stage 8 FEA models (D-108): multibody parts built from the master CAD for the static studies, saved in cad/fea/.

chassis_fea.SLDPRT   chassis tub, lid and mast as built (robot coordinates) and the four bearing housings moved from
                     the drive-module frame to the wheel stations. Everything else that loads the structure is a remote
                     mass (fea_models.json: mass, CG, seat face), applied by fea_studies.py as mass x acceleration at
                     its CG: the pan/tilt head rigidly on the mast top, the deck payload and the interior spread over
                     the deck and the floor (direct transfer, no added stiffness).
housing_fea.SLDPRT   one bearing housing in its drive-module frame (motor-mount study).
Body names set here are used by fea_studies.py.
Run: powershell -File cad/scripts/run_sw.ps1 fea_models.py
"""
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from calculations import structures  # noqa: E402
from calculations.params import load  # noqa: E402
from fea_lib import FEA_MODELS, bodies_by_name, fresh_solidworks  # noqa: E402
from swlib import L, NOTHING, P, PART_TEMPLATE, PARTS, Part, get0  # noqa: E402

INSERT_SOLIDS_AND_MATERIAL = 1 | 524288      # swInsertPartImportSolids | swInsertPartImportMaterial

GC, CH, T, LT = L("ground_clearance"), L("chassis_height"), L("chassis_wall_thickness"), L("lid_thickness")
DECK = GC + CH
LID_TOP = DECK + LT
FLOOR = GC + T
PAN_Z = DECK + L("mast_height_above_deck")
MX = L("mast_x")
WB, TW, R = L("wheelbase"), L("track_width"), L("wheel_radius")


def new_part(sw, name):
    p = Part.__new__(Part)
    p.sw, p.name = sw, name
    p.doc = sw.NewDocument(str(PART_TEMPLATE), 0, 0, 0)
    if p.doc is None:
        raise RuntimeError(f"cannot create {name}")
    p.sk, p.fm = p.doc.SketchManager, p.doc.FeatureManager
    p.links, p.notes = [], []
    p.sk.AddToDB = True
    return p


def insert(p, part, names):
    """Insert cad/parts/<part>.SLDPRT (solids + material, linked) and name its new bodies."""
    before = set(bodies_by_name(p.doc))
    feat = p.doc.InsertPart3(str(PARTS / f"{part}.SLDPRT"), INSERT_SOLIDS_AND_MATERIAL, "")
    if feat is None:
        raise RuntimeError(f"InsertPart3 failed for {part}")
    p.rebuild()
    new = [b for n, b in bodies_by_name(p.doc).items() if n not in before]
    if len(new) != len(names):
        raise RuntimeError(f"{part}: expected {len(names)} bodies, got {len(new)}")
    # several bodies (mast: flange + tube): order by volume, largest first, to match `names`
    new.sort(key=lambda b: -b.GetMassProperties(1.0)[3])      # [cx, cy, cz, volume, ...]
    for b, n in zip(new, names):
        b.Name = n
    return new


def move_body(p, name, translate=(0.0, 0.0, 0.0), rot_y=0.0):
    """Move/Copy Body: optional rotation about the SW Y axis through the origin, then a translation."""
    for kind in ("rot", "move"):
        if kind == "rot" and not rot_y:
            continue
        p.doc.ClearSelection2(True)
        b = bodies_by_name(p.doc)[name]
        sd = get0(get0(p.doc, "SelectionManager"), "CreateSelectData")
        sd.Mark = 1                                   # Move/Copy Body takes the bodies marked 1
        if not b.Select2(False, sd):
            raise RuntimeError(f"cannot select body {name}")
        if kind == "rot":
            f = p.fm.InsertMoveCopyBody2(0, 0, 0, 0, 0, 0, 0, 0, rot_y, 0, False, 1)
        else:
            f = p.fm.InsertMoveCopyBody2(*translate, 0, 0, 0, 0, 0, 0, 0, False, 1)
        if f is None:
            raise RuntimeError(f"Move/Copy Body failed for {name} ({kind})")
    p.doc.ClearSelection2(True)


def set_solver_material(p, name):
    """Inserted bodies bring no material into a study (RunAnalysis error 19) and refuse a per-body material
    (SetMaterialProperty returns 1), so the part material applies to every body. The chassis model solves with
    5052-H32 throughout: for its 6061 mast and housings E (70 vs 69 GPa), nu (0.33) and density (2680 vs 2700 kg/m^3)
    differ by under 1.5 %, and each body's stress is checked against its own material's allowable (fea_studies.py)."""
    p.doc.SetMaterialPropertyName2("Default", "SOLIDWORKS Materials", name)


def mass_plan(prm):
    """Masses of the mass bodies (kg) from the CAD groups and the spare payload (structures.py)."""
    cm = structures.cad_masses()["groups_kg"]
    spare = prm["mass_budget"]["payload_allocation"]["spare_capacity"]
    gearmotor = prm["drivetrain"]["motor"]["mass"]
    return {"head": cm["head"],
            "payload": spare + cm["deck_kit"],
            "interior": cm["interior"] + cm["tub_fittings"],
            "motor_tail": gearmotor / 2}


def disc_body(p, name, r_out, r_in, z0, z1):
    before = set(bodies_by_name(p.doc))
    p.disc(p.plane("Top Plane", z0, f"Z_{name}"), MX, 0.0, r_out, z1 - z0, r_in=r_in, merge=False)
    p.rebuild()
    new = [b for n, b in bodies_by_name(p.doc).items() if n not in before]
    if len(new) != 1:
        raise RuntimeError(f"{name}: expected one new body, got {len(new)}")
    new[0].Name = name


def mast(p, prm):
    """Mast flange, weld and tube rebuilt from the YAML dimensions as build_mast.py builds mast_tube.SLDPRT: the tube
    slip-fits in the flange bore with a radial root gap (not bonded: only the weld joins them) and a fillet weld runs
    all round on top (D-113). The tube is split into bonded segments to read sections: 0.4 t and 1.0 t above the weld
    toe (IIW hot-spot points; mast_tube / mast_hs) and fea.mast_readout_above_weld above the flange top (mast_mid /
    mast_upper). Without a weld in the YAML (rev0) the flange bore equals the tube and only the read-out split exists."""
    od, wall = L("mast_tube_od"), L("mast_tube_wall")
    ro, ft = od / 2, L("mast_tube_base_flange_thickness")
    z_ft = LID_TOP + ft
    z_sec = z_ft + prm["fea"]["mast_readout_above_weld"]
    lengths = P()["lengths_m"]
    leg, gap = lengths.get("mast_tube_weld_leg", 0.0), lengths.get("mast_tube_flange_bore_gap", 0.0)
    disc_body(p, "mast_flange", L("mast_tube_base_flange_diameter") / 2, ro + gap, LID_TOP, z_ft)
    if not leg:
        disc_body(p, "mast_tube", ro, ro - wall, LID_TOP, z_sec)
        disc_body(p, "mast_upper", ro, ro - wall, z_sec, PAN_Z)
        return z_sec
    before = set(bodies_by_name(p.doc))
    p.sketch_on("Front Plane")                          # Front Plane sketch (u, v) = robot (x, z)
    p.polygon([(MX + ro, z_ft), (MX + ro + leg, z_ft), (MX + ro, z_ft + leg)])
    p.centerline((MX, z_ft - 0.01), (MX, z_ft + 0.02))
    p.close_sketch()
    p.revolve(merge=False)
    p.rebuild()
    new = [b for n, b in bodies_by_name(p.doc).items() if n not in before]
    if len(new) != 1:
        raise RuntimeError(f"mast_weld: expected one new body, got {len(new)}")
    new[0].Name = "mast_weld"
    z_toe = z_ft + leg
    cuts = [LID_TOP, z_toe + 0.4 * wall, z_toe + 1.0 * wall, z_sec, PAN_Z]
    for name, z0, z1 in zip(("mast_tube", "mast_hs", "mast_mid", "mast_upper"), cuts, cuts[1:]):
        disc_body(p, name, ro, ro - wall, z0, z1)
    return z_sec


def chassis(sw, prm):
    p = new_part(sw, "chassis_fea")
    insert(p, "chassis_tub", ["tub"])
    insert(p, "chassis_lid", ["lid"])
    if (PARTS / "mast_doubler.SLDPRT").exists():          # F4 (D-114), bonded under the lid
        insert(p, "mast_doubler", ["mast_doubler"])
    mast(p, prm)
    # bearing housings: drive-module frame = wheel centre, axle along SW Z, +Z into the chassis (left side); the right
    # side is the same module rotated 180 deg about Y (build_assembly.py). Robot (x, y, z) -> SW (x, z, -y).
    for tag, sx, sy in (("FL", 1, 1), ("FR", 1, -1), ("RL", -1, 1), ("RR", -1, -1)):
        name = f"housing_{tag}"
        insert(p, "bearing_housing", [name])
        move_body(p, name, translate=(sx * WB / 2, R, -sy * TW / 2), rot_y=math.pi if sy < 0 else 0.0)
    m = mass_plan(prm)
    z_pay = DECK + prm["cg_estimate"]["heights"]["spare_capacity"][1]
    top = GC + L("electronics_tray_height") + L("electronics_envelope_z")
    rm = {"head": {"mass_kg": m["head"], "cg_robot_m": (MX, 0.0, PAN_Z + prm["fea"]["head_mass_height"] / 2),
                   "seat": "mast_top", "rigid": True},
          "payload": {"mass_kg": m["payload"], "cg_robot_m": (0.0, 0.0, z_pay), "seat": "deck", "rigid": False},
          "interior": {"mass_kg": m["interior"], "cg_robot_m": (0.0, 0.0, (FLOOR + top) / 2), "seat": "floor",
                       "rigid": False}}
    for tag, sx, sy in (("FL", 1, 1), ("FR", 1, -1), ("RL", -1, 1), ("RR", -1, -1)):
        rm[f"motor_{tag}"] = {"mass_kg": m["motor_tail"], "cg_robot_m": (sx * WB / 2, sy * 0.03, R), "seat": "floor",
                              "rigid": False}
    set_solver_material(p, "5052-H32")
    p.rebuild()
    path = FEA_MODELS / "chassis_fea.SLDPRT"
    if p.doc.SaveAs3(str(path), 0, 1):
        raise RuntimeError(f"save failed {path}")
    bodies = sorted(bodies_by_name(p.doc))
    sw.CloseDoc(get0(p.doc, "GetTitle"))
    return {"file": str(path.relative_to(FEA_MODELS.parents[1])), "bodies": bodies, "remote_masses": rm,
            "mass_assumptions": {
                "head": "pan stage, rotor, yoke, sensor head, cable, status light and antenna lumped on the tube top",
                "payload": "spare payload capacity + LiDAR, guard, bulkhead, gland, access panel and doubler, CG at "
                           "cg_estimate spare_capacity height, spread over the deck",
                "interior": "battery, electronics box and tray + tub fittings (bumpers, handles, e-stop, hatch cover, "
                            "sensors), CG mid-way between floor and electronics top, spread over the floor",
                "motor_tail": "half of each gearmotor through its tail bracket to the floor; the other half and the "
                              "wheel, hub and shaft reach the ground through the bearing seat (the fixture)"}}


WALL_PATCH_R = 0.060      # m: patch of tub side wall around the housing in the motor-mount model (A), fixed at its rim


def housing(sw):
    """Bearing housing in its drive-module frame on a patch of tub wall (2.5 mm, bore and outer-edge chamfer as
    build_chassis.tub), fixed at the patch rim, so the support sits away from the boss fillet (D-113). The patch is
    built before the housing is inserted, so the chamfer cut cannot touch the housing."""
    p = new_part(sw, "housing_fea")
    lengths = P()["lengths_m"]
    z_wall = L("wheel_width") / 2 + L("wheel_running_gap")
    t, rb = L("chassis_wall_thickness"), L("bearing_housing_boss_diameter") / 2
    before = set(bodies_by_name(p.doc))
    p.disc(p.plane("Front Plane", z_wall, "WallPatch"), 0.0, 0.0, WALL_PATCH_R, t, r_in=rb, merge=False)
    c = lengths.get("bearing_bore_chamfer", 0.0)
    if c:
        p.sketch_on("Top Plane")                       # Top Plane sketch (u, v) = (X, -Z); axle = module Z axis
        p.polygon([(rb, -z_wall), (rb + c, -z_wall), (rb, -(z_wall + c))])
        p.centerline((0.0, -(z_wall - 0.01)), (0.0, -(z_wall + 0.02)))
        p.close_sketch()
        p.revolve(cut=True)
    p.rebuild()
    new = [b for n, b in bodies_by_name(p.doc).items() if n not in before]
    if len(new) != 1:
        raise RuntimeError(f"wall_patch: expected one new body, got {len(new)}")
    new[0].Name = "wall_patch"
    insert(p, "bearing_housing", ["housing"])
    set_solver_material(p, "6061-T6 (SS)")
    p.rebuild()
    path = FEA_MODELS / "housing_fea.SLDPRT"
    if p.doc.SaveAs3(str(path), 0, 1):
        raise RuntimeError(f"save failed {path}")
    sw.CloseDoc(get0(p.doc, "GetTitle"))
    return {"file": str(path.relative_to(FEA_MODELS.parents[1])), "bodies": ["housing", "wall_patch"],
            "wall_patch_radius_m": WALL_PATCH_R,
            "note": "solver material 6061-T6 for both bodies (the 5052 wall differs by < 1.5 % in E, nu); the wall "
                    "patch is a local support model: its rim is fixed 25 mm outside the flange"}


def main():
    prm = load()
    sw = fresh_solidworks()
    FEA_MODELS.mkdir(parents=True, exist_ok=True)
    out = {"chassis": chassis(sw, prm), "housing": housing(sw)}
    (FEA_MODELS / "fea_models.json").write_text(json.dumps(out, indent=2), newline="\n")
    print(json.dumps(out, indent=2))


if __name__ == "__main__":
    main()
