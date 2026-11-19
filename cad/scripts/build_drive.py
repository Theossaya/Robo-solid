"""Stage 3c: drive module parts + drive_module.SLDASM (one reusable module, used x4).

Module frame (SolidWorks axes): origin = wheel centre, axle along Z, +Z points INTO the chassis
(for the left-side module; the right side is the same module rotated 180 deg about Y).
Stack along +Z:  wheel/hub  |  running gap  |  wall (outer face at z_wall)  |  housing boss
                 |  gearmotor (flange on boss end)  ->  tail bracket on the floor.
Run: .venv\\Scripts\\python cad\\scripts\\build_drive.py
"""
import json

from swlib import ASSEMBLIES, L, P, PARTS, Assembly, Part, ROOT, close_all_parts, connect, screenshot

M = P()["masses_kg"]
R = L("wheel_radius")
W = L("wheel_width")
Z_WALL = W / 2 + L("wheel_running_gap")                    # outer face of chassis side wall
Z_BOSS_END = Z_WALL + L("bearing_housing_boss_length")
Z_MOTOR_END = Z_BOSS_END + L("gearmotor_length")
Y_FLOOR = L("ground_clearance") + L("chassis_wall_thickness") - R   # chassis inner floor, axle frame


def wheel(sw):
    p = Part(sw, "wheel")
    p.disc("Front Plane", 0, 0, R, W, r_in=L("wheel_rim_diameter") / 2, d_out_expr='"wheel_diameter"',
           d_in_expr='"wheel_rim_diameter"', depth_expr='"wheel_width"', both=True)
    p.disc("Front Plane", 0, 0, L("wheel_rim_diameter") / 2, W * 0.8, r_in=L("hub_diameter") / 2,
           d_out_expr='"wheel_rim_diameter"', d_in_expr='"hub_diameter"', both=True)
    # two circumferential tread grooves (water shedding on damp floors), at +-W/4
    gw, gd = L("tyre_groove_width"), L("tyre_groove_depth")
    for i, zc in enumerate((W / 4, -W / 4)):
        pl = p.plane("Front Plane", zc, f"Groove{i}")
        p.sketch_on(pl)
        p.circle(0, 0, R + 0.002)
        p.circle(0, 0, R - gd)
        p.close_sketch()
        p.cut(gw, both=True)
    p.envelope_mass(M["wheel"])
    return p


def hub(sw):
    p = Part(sw, "wheel_hub")
    pl, d = p.z_slab(-L("hub_length") / 2, L("hub_length") / 2, "hub")
    p.disc(pl, 0, 0, L("hub_diameter") / 2, d, r_in=L("shaft_diameter") / 2,
           d_out_expr='"hub_diameter"', d_in_expr='"shaft_diameter"', depth_expr='"hub_length"')
    p.material("6061-T6 (SS)")
    return p


def shaft(sw):
    p = Part(sw, "drive_shaft")
    z0, z1 = -L("hub_length") / 2, Z_BOSS_END + 0.020          # 20 mm engagement in the gearhead coupling
    pl, d = p.z_slab(z0, z1, "shaft")
    p.disc(pl, 0, 0, L("shaft_diameter") / 2, d, d_out_expr='"shaft_diameter"')
    # B0: circlip groove just outboard of the hub, so the shaft withdraws outward by hand once the clip is off
    gw, gd = L("shaft_circlip_groove_width"), L("shaft_circlip_groove_depth")
    gp = p.plane("Front Plane", z0 + 0.003, "CirclipGroove")
    p.sketch_on(gp)
    p.circle(0, 0, L("shaft_diameter") / 2 + 0.001)
    p.circle(0, 0, L("shaft_diameter") / 2 - gd)
    p.close_sketch()
    p.cut(gw, both=True)
    p.material("Plain Carbon Steel")
    return p


def housing(sw):
    p = Part(sw, "bearing_housing")
    ft = L("bearing_housing_flange_thickness")
    pl, d = p.z_slab(Z_WALL - ft, Z_WALL, "flange")
    p.disc(pl, 0, 0, L("bearing_housing_flange_diameter") / 2, d, r_in=L("bearing_od") / 2,
           d_out_expr='"bearing_housing_flange_diameter"', d_in_expr='"bearing_od"',
           depth_expr='"bearing_housing_flange_thickness"')
    pl, d = p.z_slab(Z_WALL, Z_BOSS_END, "boss")
    p.disc(pl, 0, 0, L("bearing_housing_boss_diameter") / 2, d, r_in=L("bearing_od") / 2,
           d_out_expr='"bearing_housing_boss_diameter"', d_in_expr='"bearing_od"',
           depth_expr='"bearing_housing_boss_length"')
    # F3 (D-113): machined fillet in the boss-to-flange corner (wall side), revolved about the axle (module Z axis).
    # Top Plane sketch (u, v) = (X, -Z). The tub bore chamfer (bearing_bore_chamfer) clears it.
    rf, rb = L("bearing_housing_boss_fillet_radius"), L("bearing_housing_boss_diameter") / 2
    p.sketch_on("Top Plane")
    p.sk.CreateLine(rb, -Z_WALL, 0, rb + rf, -Z_WALL, 0)
    p.sk.CreateArc(rb + rf, -(Z_WALL + rf), 0, rb + rf, -Z_WALL, 0, rb, -(Z_WALL + rf), 0, 1)
    p.sk.CreateLine(rb, -(Z_WALL + rf), 0, rb, -Z_WALL, 0)
    p.centerline((0.0, -(Z_WALL - 0.01)), (0.0, -(Z_BOSS_END + 0.01)))
    p.close_sketch()
    p.revolve()
    p.material("6061-T6 (SS)")
    return p


def bearing(sw):
    p = Part(sw, "bearing_6202")
    bw = L("bearing_width")
    z0 = Z_WALL + L("bearing_seat_offset")                        # D-116: outboard face (was 4 mm inside the wall)
    pl, d = p.z_slab(z0, z0 + bw, "brg")
    p.disc(pl, 0, 0, L("bearing_od") / 2, d, r_in=L("bearing_id") / 2,
           d_out_expr='"bearing_od"', d_in_expr='"bearing_id"', depth_expr='"bearing_width"')
    p.material("Plain Carbon Steel")
    return p


def gearmotor(sw):
    p = Part(sw, "gearmotor")
    pl, d = p.z_slab(Z_BOSS_END, Z_MOTOR_END, "motor")
    p.disc(pl, 0, 0, L("gearmotor_diameter") / 2, d, d_out_expr='"gearmotor_diameter"',
           depth_expr='"gearmotor_length"')
    # output coupling bore for the 20 mm shaft engagement
    p.sketch_on(pl)
    p.circle(0, 0, L("shaft_diameter") / 2)
    p.close_sketch()
    p.cut(0.020, reverse=True)
    p.envelope_mass(M["gearmotor"])
    return p


def tail_bracket(sw):
    """Saddle plate supporting the motor tail, bolted to the chassis floor."""
    p = Part(sw, "motor_tail_bracket")
    t = L("motor_bracket_thickness")
    z0 = Z_MOTOR_END - 0.030
    pl, d = p.z_slab(z0, z0 + t, "brkt")
    top = 0.010
    h = top - Y_FLOOR
    p.block(pl, 0, Y_FLOOR + h / 2, L("gearmotor_diameter") + 0.020, h, d,
            depth_expr='"motor_bracket_thickness"')
    p.sketch_on(pl)
    p.circle(0, 0, L("gearmotor_diameter") / 2)
    p.close_sketch()
    p.cut(two_sided=True)
    p.material("6061-T6 (SS)")
    return p


BUILDERS = (wheel, hub, shaft, housing, bearing, gearmotor, tail_bracket)


def main(only=None):
    sw = connect()
    out = ROOT / "cad" / "exports" / "drive_report.json"
    report = json.loads(out.read_text()) if out.exists() else {}
    for build in BUILDERS:
        if only and build.__name__ not in only:
            continue
        p = build(sw)
        mp = p.save()
        report[p.name] = {"mass_kg": round(mp["mass_kg"], 3), "driven_dims": len(p.links)}
        print(p.name, report[p.name])

    if not only or "asm" in only:
        a = Assembly(sw, "drive_module")
        for name in ("wheel", "wheel_hub", "drive_shaft", "bearing_housing", "bearing_6202", "gearmotor",
                     "motor_tail_bracket"):
            a.add(PARTS / f"{name}.SLDPRT")
        a.rebuild()
        report["drive_module"] = {"mass_kg": round(a.massprops()["mass_kg"], 3),
                                  "interferences": a.interference(),
                                  "screenshots": screenshot(a.doc, "drive_module", ("*Isometric", "*Top"))}
        a.save()
        print("drive_module", report["drive_module"]["mass_kg"], "kg; interferences:",
              report["drive_module"]["interferences"])
        close_all_parts(sw)
    out.write_text(json.dumps(report, indent=2))


if __name__ == "__main__":
    import sys
    main(sys.argv[1:] or None)
