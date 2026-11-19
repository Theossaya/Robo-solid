"""Stage 3 closure: field-robot fittings (approved list, 2026-10-17). Top-down, robot coordinates.

Placement rules (verified by audit_cad.py): inside the existing 720 x 540 mm envelope, nothing in the
LiDAR scan plane except the single guard post (on the rear bearing, inside the mast's shadow), clear
of the battery hatch, ultrasonic sensors and pan/tilt sweep.
Sketch planes: Top (u, v) = robot (x, y); Right (u, v) = robot (y, z); extrusions follow the plane normal.
Run: run_sw.ps1 build_fittings.py [part ...]
"""
import json

from swlib import L, P, Part, ROOT, connect

M = P()["masses_kg"]
GC, CH = L("ground_clearance"), L("chassis_height")
DECK = GC + CH
LID_TOP = DECK + L("lid_thickness")
CL, CW = L("chassis_length"), L("chassis_width")
BUMPER_FRONT = CL / 2 + L("bumper_depth")
MX = L("mast_x")


def bumper_strips(sw):
    """Rubber impact strip along the bottom edge of both bumper faces (below the ultrasonics)."""
    p = Part(sw, "bumper_strips")
    t, h = L("rubber_strip_thickness"), L("rubber_strip_height")
    pl = p.plane("Top Plane", L("bumper_bottom_above_floor"), "StripBase")
    for sx in (1, -1):
        p.block(pl, sx * (BUMPER_FRONT + t / 2), 0, t, CW, h, depth_expr='"rubber_strip_height"')
    p.density(1100.0)                      # EPDM / natural rubber
    return p


def estop(sw):
    """Mushroom E-stop on the rear wall, above the bumper, beside the rear handle."""
    p = Part(sw, "estop")
    bd, bs = L("estop_base_depth"), L("estop_base_size")
    zc, y = DECK - L("estop_z_below_deck"), L("estop_y")
    pl = p.plane("Top Plane", zc - bs / 2, "EstopBase")
    p.block(pl, -CL / 2 - bd / 2, y, bd, bs, bs, depth_expr='"estop_base_size"')
    mh = L("estop_mushroom_height")
    rp = p.plane("Right Plane", -CL / 2 - bd - mh, "MushroomFace")
    p.sketch_on(rp)
    p.circle(y, zc, L("estop_mushroom_diameter") / 2)
    p.close_sketch()
    p.extrude(mh)                          # +x, back onto the base
    p.envelope_mass(M["estop"])
    return p


def status_light(sw):
    p = Part(sw, "status_light")
    pl = p.plane("Top Plane", DECK + L("status_light_z_above_deck"), "LightBase")
    p.disc(pl, MX, 0, L("status_light_diameter") / 2, L("status_light_height"), r_in=L("mast_tube_od") / 2,
           d_out_expr='"status_light_diameter"', d_in_expr='"mast_tube_od"', depth_expr='"status_light_height"')
    p.envelope_mass(M["status_light"])
    return p


def handles(sw):
    """Two U-bar lift handles bolted to the tub end walls (load path into the tub, not the lid)."""
    p = Part(sw, "handles")
    so, bd, ln = L("handle_standoff"), L("handle_bar_diameter"), L("handle_length")
    zc = DECK - L("handle_z_below_deck")
    pl = p.plane("Top Plane", zc - bd / 2, "HandleBase")
    for sx, yc in ((1, 0.0), (-1, L("handle_rear_y"))):
        wall = sx * CL / 2
        for sy in (1, -1):                                         # legs
            p.block(pl, wall + sx * so / 2, yc + sy * (ln / 2 - bd / 2), so, bd, bd)
        p.block(pl, wall + sx * (so - bd / 2), yc, bd, ln, bd)     # grip bar
    p.material("6061-T6 (SS)")
    return p


def antenna_mount(sw):
    """Clamp on the mast with a vertical stub antenna behind it (above the LiDAR scan plane)."""
    p = Part(sw, "antenna_mount")
    z0 = DECK + L("antenna_z_above_deck")
    off, ad, al = L("antenna_radial_offset"), L("antenna_diameter"), L("antenna_length")
    pl = p.plane("Top Plane", z0, "ClampBase")
    p.disc(pl, MX, 0, L("mast_tube_od") / 2 + 0.007, 0.020, r_in=L("mast_tube_od") / 2,
           d_in_expr='"mast_tube_od"')
    r_clamp = L("mast_tube_od") / 2 + 0.007
    arm = off - r_clamp                                    # from the clamp's outer face to the antenna axis
    p.block(pl, MX - r_clamp - arm / 2, 0, arm, 0.016, 0.010)
    pl2 = p.plane("Top Plane", z0 + 0.010, "AntennaBase")
    p.disc(pl2, MX - off, 0, ad / 2, al, d_out_expr='"antenna_diameter"', depth_expr='"antenna_length"')
    p.envelope_mass(M["antenna"])
    return p


def charging_contacts(sw):
    """Two spring-contact pads on the rear bumper face, between the ultrasonic sensors."""
    p = Part(sw, "charging_contacts")
    w, h, pr = L("charging_contacts_width"), L("charging_contacts_height"), L("charging_contacts_protrusion")
    pl = p.plane("Top Plane", L("charging_contacts_z_above_floor") - h / 2, "ContactBase")
    for sy in (1, -1):
        p.block(pl, -BUMPER_FRONT - pr / 2, sy * L("charging_contacts_y"), pr, w, h)
    p.envelope_mass(M["charging_contacts"])
    return p


def lidar_guard(sw):
    """Top cap over the LiDAR on one post placed on the rear bearing (already shadowed by the mast)."""
    p = Part(sw, "lidar_guard")
    lidar_top = DECK + L("lidar_z_above_deck") + L("lidar_envelope_height") / 2
    cap_z = lidar_top + L("lidar_guard_cap_gap")
    lx = L("lidar_x")
    cpl = p.plane("Top Plane", cap_z, "CapBase")
    p.disc(cpl, lx, 0, L("lidar_guard_cap_diameter") / 2, L("lidar_guard_cap_thickness"),
           d_out_expr='"lidar_guard_cap_diameter"', depth_expr='"lidar_guard_cap_thickness"')
    ppl = p.plane("Top Plane", LID_TOP, "PostBase")
    p.disc(ppl, lx - L("lidar_guard_post_radius"), 0, L("lidar_guard_post_diameter") / 2, cap_z - LID_TOP,
           d_out_expr='"lidar_guard_post_diameter"')
    p.material("6061-T6 (SS)")
    return p


def cable_gland(sw):
    """M20 gland under the lid at the mast base (harness entry from the mast into the tub)."""
    p = Part(sw, "cable_gland")
    gl = L("cable_gland_length")
    pl = p.plane("Top Plane", DECK - gl, "GlandBase")
    p.disc(pl, MX, 0, L("cable_gland_diameter") / 2, gl, d_out_expr='"cable_gland_diameter"',
           depth_expr='"cable_gland_length"')
    p.envelope_mass(M["cable_gland"])
    return p


def lidar_bulkhead(sw):
    """C: IP67 M12 8-pin panel-mount receptacle in the lid with the LiDAR's right-angle plug mated.
    Bodies: receptacle below the lid, flange + lock nut on top, plug envelope above the flange."""
    p = Part(sw, "lidar_bulkhead")
    x, y = L("lidar_bulkhead_x"), L("lidar_bulkhead_y")
    body_l, fh = L("lidar_bulkhead_body_length"), L("lidar_bulkhead_flange_height")
    below = p.plane("Top Plane", DECK - body_l, "ReceptacleBase")
    p.disc(below, x, y, L("lidar_bulkhead_body_diameter") / 2, body_l + L("lid_thickness"),
           d_out_expr='"lidar_bulkhead_body_diameter"')
    top = p.plane("Top Plane", LID_TOP, "FlangeBase")
    p.disc(top, x, y, L("lidar_bulkhead_flange_diameter") / 2, fh, d_out_expr='"lidar_bulkhead_flange_diameter"',
           merge=False)
    px, py, pz = L("lidar_bulkhead_plug_size_x"), L("lidar_bulkhead_plug_size_y"), L("lidar_bulkhead_plug_size_z")
    plug = p.plane("Top Plane", LID_TOP + fh, "PlugBase")
    p.block(plug, x, y, px, py, pz, merge=False)
    p.envelope_mass(M["lidar_bulkhead"])
    return p


BUILDERS = (bumper_strips, estop, status_light, handles, antenna_mount, charging_contacts, lidar_guard, cable_gland,
            lidar_bulkhead)


def main(only=None):
    sw = connect()
    out = ROOT / "cad" / "exports" / "fittings_report.json"
    report = json.loads(out.read_text()) if out.exists() else {}
    for build in BUILDERS:
        if only and build.__name__ not in only:
            continue
        p = build(sw)
        mp = p.save()
        report[p.name] = {"mass_kg": round(mp["mass_kg"], 3), "driven_dims": len(p.links),
                          "globals_linked": p.globals_linked, "notes": p.notes}
        print(p.name, report[p.name])
    out.write_text(json.dumps(report, indent=2))


if __name__ == "__main__":
    import sys
    main(sys.argv[1:] or None)
