"""Stage 3a: master layout part (skeleton). Sketches + envelope bodies, all driven by globals.

Robot frame -> SolidWorks: x -> X, y -> -Z, z -> Y. Origin on the floor under the wheelbase centre.
Run: .venv\\Scripts\\python cad\\scripts\\build_layout.py
"""
import json

from swlib import L, P, Part, ROOT, connect, screenshot


def main():
    sw = connect()
    p = Part(sw, "rover_layout")
    wb, tr, r = L("wheelbase"), L("track_width"), L("wheel_radius")
    cl, cw, ch, gc = L("chassis_length"), L("chassis_width"), L("chassis_height"), L("ground_clearance")

    # --- Footprint (Top Plane: sketch u = robot x, v = robot y) ---------------------------
    p.sketch_on("Top Plane")
    contact = p.rect(0, 0, wb, tr)
    for s in contact:
        s.ConstructionGeometry = True
    p.dim_rect(contact, '"wheelbase"', '"track_width"')
    body = p.rect(0, 0, cl, cw)
    p.dim_rect(body, '"chassis_length"', '"chassis_width"')
    footprint = p.close_sketch()

    # --- Side profile (Front Plane: sketch u = robot x, v = robot z) ----------------------
    p.sketch_on("Front Plane")
    for sx, tag in ((1, "front"), (-1, "rear")):
        c = p.circle(sx * wb / 2, r, r)
        p.dim_circle(c, (sx * wb / 2, r), r, '"wheel_diameter"')
        centre = get_center(c)
        p.dim_to_origin(centre, True, (sx * wb / 4, -0.03), '"wheelbase" / 2')
        p.dim_to_origin(centre, False, (sx * (wb / 2 + r + 0.03), r / 2), '"wheel_radius"')
    side = p.rect(0, gc + ch / 2, cl, ch)
    p.dim_rect(side, '"chassis_length"', '"chassis_height"')
    profile = p.close_sketch()

    # --- Envelope bodies (separate bodies, not merged) -------------------------------------
    t = L("chassis_wall_thickness")
    floor = p.plane("Top Plane", gc + t, "ChassisFloor")
    bx, by, bz = L("battery_envelope_x"), L("battery_envelope_y"), L("battery_envelope_z")
    p.block(floor, 0, 0, bx, by, bz, '"battery_envelope_x"', '"battery_envelope_y"', '"battery_envelope_z"', merge=False)

    tray = p.plane("Top Plane", gc + L("electronics_tray_height"), "ElectronicsTray")
    ex, ey, ez = L("electronics_envelope_x"), L("electronics_envelope_y"), L("electronics_envelope_z")
    p.block(tray, 0, 0, ex, ey, ez, '"electronics_envelope_x"', '"electronics_envelope_y"', '"electronics_envelope_z"', merge=False)

    deck = p.plane("Top Plane", gc + ch, "Deck")
    p.disc(deck, L("mast_x"), 0, L("mast_tube_od") / 2, L("mast_height_above_deck"),
           d_out_expr='"mast_tube_od"', depth_expr='"mast_height_above_deck"', merge=False)
    p.disc(deck, L("lidar_x") if "lidar_x" in P()["lengths_m"] else 0.24, 0, L("lidar_envelope_diameter") / 2,
           L("lidar_envelope_height"), d_out_expr='"lidar_envelope_diameter"',
           depth_expr='"lidar_envelope_height"', merge=False)

    p.rebuild()
    shots = screenshot(p.doc, "layout")
    box = p.doc.GetPartBox(True)
    size_mm = [round(abs(box[i + 3] - box[i]) * 1000, 1) for i in range(3)]
    mp = p.save()
    report = {"part": "rover_layout", "sketches": [footprint, profile], "bbox_mm_XYZ": size_mm,
              "equations": p.links, "screenshots": shots}
    out = ROOT / "cad" / "exports" / "layout_report.json"
    out.write_text(json.dumps(report, indent=2))
    print(json.dumps({k: v for k, v in report.items() if k != "equations"}, indent=1))
    print(f"{len(p.links)} driven dimensions")


def get_center(circle_seg):
    from swlib import get0
    return get0(circle_seg, "GetCenterPoint2")


if __name__ == "__main__":
    main()
