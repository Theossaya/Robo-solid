"""Stage 3b: chassis tub, lid, electronics tray, battery and electronics envelopes.

Modelled top-down in robot coordinates (SolidWorks X fwd, Y up, Z = -robot y; origin on the floor
under the wheelbase centre), so every part is inserted into the top assembly at the origin.
Run: .venv\\Scripts\\python cad\\scripts\\build_chassis.py
"""
import json

from swlib import L, P, Part, ROOT, connect, screenshot

M = P()["masses_kg"]


def tub(sw):
    p = Part(sw, "chassis_tub")
    cl, cw, ch, gc, t = L("chassis_length"), L("chassis_width"), L("chassis_height"), L("ground_clearance"), L("chassis_wall_thickness")
    wb, r = L("wheelbase"), L("wheel_radius")
    base = p.plane("Top Plane", gc, "ChassisUnderside")
    p.block(base, 0, 0, cl, cw, ch, '"chassis_length"', '"chassis_width"', '"chassis_height"')
    p.shell_open_top(t, (0.0, gc + ch, 0.0))
    p.drive("D1@Shell1", '"chassis_wall_thickness"')

    # Bearing-housing bores in both side walls at each axle
    p.sketch_on("Front Plane")
    for sx in (1, -1):
        c = p.circle(sx * wb / 2, r, L("bearing_housing_boss_diameter") / 2)
        p.dim_circle(c, (sx * wb / 2, r), L("bearing_housing_boss_diameter") / 2, '"bearing_housing_boss_diameter"')
    p.close_sketch()
    p.cut(two_sided=True)
    # F3 (D-113): 45 deg chamfer on the outer edge of each bore, so the bearing housing's boss fillet seats clear of
    # the wall. Revolve cut about each axle line, on a plane through it (both walls in one sketch).
    c = L("bearing_bore_chamfer")
    rb = L("bearing_housing_boss_diameter") / 2
    for i, sx in enumerate((1, -1)):
        p.sketch_on(p.plane("Right Plane", sx * wb / 2, f"BoreChamfer{i}"))
        for su in (1, -1):                           # Right Plane sketch u runs along SW Z (both walls, symmetric)
            p.polygon([(su * cw / 2, r + rb), (su * cw / 2, r + rb + c), (su * (cw / 2 - c), r + rb)])
        p.centerline((-cw, r), (cw, r))
        p.close_sketch()
        p.revolve(cut=True)

    # Battery hatch in the LEFT wall (robot +y = SolidWorks -Z): battery slides out sideways
    hw = L("battery_envelope_x") + 2 * L("battery_hatch_clearance")
    hh = L("battery_hatch_height")
    p.sketch_on("Front Plane")
    segs = p.rect(0, gc + t + hh / 2, hw, hh)
    p.dim_rect(segs, '"battery_envelope_x" + 2 * "battery_hatch_clearance"', '"battery_hatch_height"')
    p.fillet_rect_corners(segs, L("battery_hatch_corner_radius"))   # F3 (D-113): no sharp internal corners
    p.close_sketch()
    # NB: a Front-Plane cut with reverse=False goes towards -Z (robot left); verified by
    # check_tub_hatch.py (left outer wall loses the hatch area).
    p.cut(through_all=True, reverse=False)
    # 6x M4 tapping holes for the hatch cover (left wall only; Front-Plane through-all cut goes -Z = left)
    p.sketch_on("Front Plane")
    for x, z in hatch_screw_positions():
        p.circle(x, z, 0.00165)                     # M4 tap drill 3.3 mm
    p.close_sketch()
    p.cut(through_all=True, reverse=False)
    p.material("5052-H32")
    return p


def access_opening():
    return L("access_panel_opening_x_min"), L("access_panel_opening_x_max"), L("access_panel_opening_y")


def access_panel_outline():
    """Panel/doubler outer outline: 20 mm overlap, reduced to 12 mm on the guard-post (+x) side."""
    x0, x1, oy = access_opening()
    ov, ovp = L("access_panel_overlap"), L("access_panel_overlap_post_side")
    return x0 - ov, x1 + ovp, oy / 2 + ov


def access_panel_screws():
    """8 captive M5 on the overlap band centre lines: 3 per long side, 1 per short side."""
    x0, x1, oy = access_opening()
    px0, px1, py = access_panel_outline()
    xa, xb = (px0 + x0) / 2, (x1 + px1) / 2
    yb = (oy / 2 + py) / 2
    return [(x, sy * yb) for x in (xa, (x0 + x1) / 2, xb) for sy in (1, -1)] + [(xa, 0.0), (xb, 0.0)]


def access_panel(sw):
    """A1: 3 mm 5052 panel + 1 mm EPDM gasket frame on the lid top; 8x captive M5."""
    p = Part(sw, "access_panel")
    x0, x1, oy = access_opening()
    px0, px1, py = access_panel_outline()
    lid_top = L("ground_clearance") + L("chassis_height") + L("lid_thickness")
    gk, t = L("access_panel_gasket"), L("access_panel_thickness")
    gpl = p.plane("Top Plane", lid_top, "GasketBase")
    p.sketch_on(gpl)
    p.rect((px0 + px1) / 2, 0.0, px1 - px0, 2 * py)
    p.fillet_rect_corners(p.rect((x0 + x1) / 2, 0.0, x1 - x0, oy), L("access_panel_opening_corner_radius"))   # D-116
    p.close_sketch()
    p.extrude(gk, merge=False)
    ppl = p.plane("Top Plane", lid_top + gk, "PanelBase")
    p.block(ppl, (px0 + px1) / 2, 0.0, px1 - px0, 2 * py, t, merge=False)
    p.sketch_on(p.plane("Top Plane", lid_top + (gk + t) / 2, "ScrewMid"))
    for x, y in access_panel_screws():
        p.circle(x, y, L("access_panel_screw_hole") / 2)
    p.close_sketch()
    p.cut(gk + t + 0.002, both=True)
    p.material("5052-H32")
    return p


def lid_doubler(sw):
    """A1: 3 mm doubler frame under the lid around the opening (restores lid stiffness near the mast)."""
    p = Part(sw, "lid_doubler")
    x0, x1, oy = access_opening()
    px0, px1, py = access_panel_outline()
    t = L("access_panel_doubler_thickness")
    deck = L("ground_clearance") + L("chassis_height")
    pl = p.plane("Top Plane", deck - t, "DoublerBase")
    p.sketch_on(pl)
    p.rect((px0 + px1) / 2, 0.0, px1 - px0, 2 * py)
    p.fillet_rect_corners(p.rect((x0 + x1) / 2, 0.0, x1 - x0, oy), L("access_panel_opening_corner_radius"))   # D-116
    p.close_sketch()
    p.extrude(t, merge=False)
    p.sketch_on(p.plane("Top Plane", deck - t / 2, "DoublerMid"))
    for x, y in access_panel_screws():
        p.circle(x, y, 0.0021)                  # clinch-nut pilot (modelled as a hole)
    p.close_sketch()
    p.cut(t + 0.002, both=True)
    p.material("5052-H32")
    return p


def hatch_geometry():
    gc, t = L("ground_clearance"), L("chassis_wall_thickness")
    hw = L("battery_envelope_x") + 2 * L("battery_hatch_clearance")
    z0 = gc + t
    return hw, z0, z0 + L("battery_hatch_height")


def hatch_screw_positions():
    """2 along the top flange, 2 on each side flange; the bottom edge is only the 2.5 mm floor strip."""
    hw, z0, z1 = hatch_geometry()
    f = L("battery_hatch_cover_flange")
    top = [(sx * 0.060, z1 + f / 2) for sx in (1, -1)]
    sides = [(sx * (hw / 2 + f / 2), z) for sx in (1, -1) for z in (z0 + 0.035, z1 - 0.015)]
    return top + sides


def hatch_cover(sw):
    """2 mm 5052 cover + 1 mm EPDM gasket frame over the left battery hatch; 6x captive M4.
    Bottom edge stops at the tub underside so ground clearance is unchanged."""
    p = Part(sw, "battery_hatch_cover")
    hw, z0, z1 = hatch_geometry()
    f, ct, gk = L("battery_hatch_cover_flange"), L("battery_hatch_cover_thickness"), L("battery_hatch_cover_gasket")
    cw = L("chassis_width")
    bottom, top = L("ground_clearance"), z1 + f
    w, h, zc = hw + 2 * f, top - bottom, (top + bottom) / 2
    cover = p.plane("Front Plane", -(cw / 2 + gk + ct), "CoverOuter")
    p.block(cover, 0.0, zc, w, h, ct, depth_expr='"battery_hatch_cover_thickness"')
    gasket = p.plane("Front Plane", -(cw / 2 + gk), "GasketOuter")
    p.sketch_on(gasket)
    p.rect(0.0, zc, w, h)
    p.rect(0.0, (z0 + z1) / 2, hw, z1 - z0)
    p.close_sketch()
    p.extrude(gk, merge=False)
    p.sketch_on("Front Plane")
    for x, z in hatch_screw_positions():
        p.circle(x, z, L("battery_hatch_cover_screw_hole") / 2)
    p.close_sketch()
    p.cut(two_sided=True)
    p.material("5052-H32")
    return p


def battery_connector(sw):
    """Main power connector on the battery's hatch-side face (+y), plug facing the hatch."""
    p = Part(sw, "battery_connector")
    sx, sy, sz = L("battery_connector_size_x"), L("battery_connector_size_y"), L("battery_connector_size_z")
    top = L("ground_clearance") + L("chassis_wall_thickness") + L("battery_envelope_z")
    z0 = top - L("battery_connector_z_below_battery_top") - sz
    pl = p.plane("Top Plane", z0, "ConnBase")
    p.block(pl, 0.0, L("battery_envelope_y") / 2 + sy / 2, sx, sy, sz)
    p.envelope_mass(P()["masses_kg"]["battery_connector"])
    return p


def lid(sw):
    p = Part(sw, "chassis_lid")
    cl, cw, ch, gc = L("chassis_length"), L("chassis_width"), L("chassis_height"), L("ground_clearance")
    lip, lt = L("lid_lip"), L("lid_thickness")
    deck = p.plane("Top Plane", gc + ch, "Deck")
    p.sketch_on(deck)
    segs = p.rect(0, 0, cl + 2 * lip, cw + 2 * lip)
    p.dim_rect(segs, '"chassis_length" + 2 * "lid_lip"', '"chassis_width" + 2 * "lid_lip"')
    p.fillet_rect_corners(segs, L("lid_corner_radius"))         # rounded plan corners (handling safety)
    p.close_sketch()
    p.extrude(lt, '"lid_thickness"')
    # Cable pass-through at the mast base; LiDAR via the M12 bulkhead (C) instead of an open cable hole
    p.sketch_on(deck)
    p.circle(L("mast_x"), 0, 0.015)
    p.circle(L("lidar_bulkhead_x"), L("lidar_bulkhead_y"), L("lidar_bulkhead_hole") / 2)
    # A1: electronics access opening + 8 panel screw holes (clinch nuts in the doubler)
    x0, x1, oy = access_opening()
    p.fillet_rect_corners(p.rect((x0 + x1) / 2, 0.0, x1 - x0, oy), L("access_panel_opening_corner_radius"))   # D-116: no sharp corners
    for x, y in access_panel_screws():
        p.circle(x, y, L("access_panel_screw_hole") / 2)
    # M5 clearance holes into the tub wall flange line, 10 around the edge
    hx, hy = cl / 2 - 0.012, cw / 2 - 0.012
    for x in (-hx, -hx / 2, 0, hx / 2, hx):
        for y in (-hy, hy):
            p.circle(x, y, 0.00275)
    p.close_sketch()
    p.cut(two_sided=True)
    p.material("5052-H32")
    return p


def tray(sw):
    p = Part(sw, "electronics_tray")
    gc, t = L("ground_clearance"), L("chassis_wall_thickness")
    cw = L("chassis_width")
    th = 0.003
    top = gc + L("electronics_tray_height")
    pl = p.plane("Top Plane", top - th, "TrayUnderside")
    p.block(pl, 0, 0, L("electronics_envelope_x") + 0.04, cw - 2 * t - 0.004, th,
            '"electronics_envelope_x" + 40mm', '"chassis_width" - 2 * "chassis_wall_thickness" - 4mm')
    p.material("5052-H32")
    return p


def battery(sw):
    p = Part(sw, "battery_pack")
    gc, t = L("ground_clearance"), L("chassis_wall_thickness")
    pl = p.plane("Top Plane", gc + t, "ChassisFloor")
    p.block(pl, 0, 0, L("battery_envelope_x"), L("battery_envelope_y"), L("battery_envelope_z"),
            '"battery_envelope_x"', '"battery_envelope_y"', '"battery_envelope_z"')
    p.envelope_mass(M["battery_pack"])
    return p


def electronics(sw):
    p = Part(sw, "electronics_box")
    gc = L("ground_clearance")
    pl = p.plane("Top Plane", gc + L("electronics_tray_height"), "TrayTop")
    p.block(pl, 0, 0, L("electronics_envelope_x"), L("electronics_envelope_y"), L("electronics_envelope_z"),
            '"electronics_envelope_x"', '"electronics_envelope_y"', '"electronics_envelope_z"')
    p.envelope_mass(M["electronics"])
    return p


def mast_doubler(sw):
    """F4 (D-114): 5052 plate under the lid around the mast base, clamped with the lid by the mast-flange bolts, so the
    mast moment spreads over a stiffer region of the deck. Clear of the A1 opening frame, the lid edge bolts and the
    harness gland (clearance hole); corners rounded."""
    p = Part(sw, "mast_doubler")
    t = L("mast_doubler_thickness")
    x0, x1, hw = L("mast_doubler_x_min"), L("mast_doubler_x_max"), L("mast_doubler_half_width")
    deck = L("ground_clearance") + L("chassis_height")
    p.sketch_on(p.plane("Top Plane", deck - t, "DoublerBase"))
    segs = p.rect((x0 + x1) / 2, 0.0, x1 - x0, 2 * hw)
    p.dim_rect(segs, '"mast_doubler_x_max" - "mast_doubler_x_min"', '2 * "mast_doubler_half_width"')
    p.fillet_rect_corners(segs, L("mast_doubler_corner_radius"))
    c = p.circle(L("mast_x"), 0.0, L("mast_doubler_hole_diameter") / 2)
    p.dim_circle(c, (L("mast_x"), 0.0), L("mast_doubler_hole_diameter") / 2, '"mast_doubler_hole_diameter"')
    p.close_sketch()
    p.extrude(t, '"mast_doubler_thickness"')
    p.material("5052-H32")
    return p


def main(only=None):
    sw = connect()
    out = ROOT / "cad" / "exports" / "chassis_report.json"
    report = json.loads(out.read_text()) if out.exists() else {}
    for build in (tub, lid, tray, battery, electronics, hatch_cover, battery_connector, access_panel, lid_doubler,
                  mast_doubler):
        if only and build.__name__ not in only:
            continue
        p = build(sw)
        p.rebuild()
        if build is tub:
            report["screenshots_tub"] = screenshot(p.doc, "chassis_tub", ("*Isometric", "*Left"))
        mp = p.save()
        report[p.name] = {"mass_kg": round(mp["mass_kg"], 3), "driven_dims": len(p.links)}
        print(p.name, report[p.name])
    out.write_text(json.dumps(report, indent=2))


if __name__ == "__main__":
    import sys
    main(sys.argv[1:] or None)
