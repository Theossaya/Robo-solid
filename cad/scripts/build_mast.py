"""Stage 3d: mast, pan/tilt head, LiDAR, IMU, bumpers, ultrasonic array.

Top-down in robot coordinates like build_chassis.py. Top Plane sketch (u, v) = robot (x, y).
Run: .venv\\Scripts\\python cad\\scripts\\build_mast.py [part ...]
"""
import json

from swlib import L, P, Part, ROOT, connect

M = P()["masses_kg"]
GC, CH, LT = L("ground_clearance"), L("chassis_height"), L("lid_thickness")
DECK = GC + CH                       # chassis top (= URDF deck_z reference)
LID_TOP = DECK + LT
PAN_Z = DECK + L("mast_height_above_deck")
TILT_Z = PAN_Z + L("tilt_axis_above_pan")
MX = L("mast_x")


def mast(sw):
    p = Part(sw, "mast_tube")
    pl = p.plane("Top Plane", LID_TOP, "LidTop")
    # base flange and tube as separate bodies (welded joint), so audits see the tube's true section
    p.disc(pl, MX, 0, L("mast_tube_base_flange_diameter") / 2, L("mast_tube_base_flange_thickness"),
           r_in=L("mast_tube_od") / 2, d_out_expr='"mast_tube_base_flange_diameter"',
           depth_expr='"mast_tube_base_flange_thickness"')
    p.disc(pl, MX, 0, L("mast_tube_od") / 2, PAN_Z - LID_TOP, r_in=L("mast_tube_od") / 2 - L("mast_tube_wall"),
           d_out_expr='"mast_tube_od"', depth_expr='"mast_height_above_deck" - "lid_thickness"', merge=False)
    p.material("6061 Alloy")
    return p


def pan_housing(sw):
    p = Part(sw, "pan_housing")
    pl = p.plane("Top Plane", PAN_Z, "PanAxis")
    p.disc(pl, MX, 0, L("pan_housing_diameter") / 2, L("pan_housing_height"),
           d_out_expr='"pan_housing_diameter"', depth_expr='"pan_housing_height"')
    p.envelope_mass(M["pan_tilt_drive"])
    return p


def tilt_yoke(sw):
    p = Part(sw, "tilt_yoke")
    t, w, ah = L("tilt_yoke_thickness"), L("tilt_yoke_width"), L("tilt_yoke_arm_height")
    base_z = PAN_Z + L("pan_housing_height")
    pl = p.plane("Top Plane", base_z, "YokeBase")
    p.block(pl, MX, 0, 0.070, w, t, depth_expr='"tilt_yoke_thickness"')
    for sy in (1, -1):
        p.block(pl, MX, sy * (w / 2 - t / 2), 0.060, t, ah)
    p.material("6061 Alloy")
    return p


def head(sw):
    p = Part(sw, "sensor_head")
    hx, hy, hz = L("head_size_x"), L("head_size_y"), L("head_size_z")
    pl = p.plane("Top Plane", TILT_Z - hz / 2, "HeadBottom")
    p.block(pl, MX, 0, hx, hy, hz, '"head_size_x"', '"head_size_y"', '"head_size_z"')
    # lens bosses: RGB on the centreline, thermal offset to the robot's right (sensors.thermal.y_on_head)
    fr = p.plane("Right Plane", MX + hx / 2, "HeadFront")
    hood_len, hood_wall = L("lens_hood_length"), L("lens_hood_wall")
    hood_plane = p.plane("Right Plane", MX + hx / 2 + 0.012, "HoodBase")
    for (u, r) in ((0.0, 0.016), (L("thermal_y_on_head"), 0.012)):
        p.sketch_on(fr)
        # Right Plane sketch: u = robot y, v = robot z (verified by probe_mapping.py)
        p.circle(u, TILT_Z, r)
        p.close_sketch()
        p.extrude(0.012)
        # lens hood: thin tube 2 mm outside the lens boss, 15 mm long (glare / rain shield)
        p.sketch_on(hood_plane)
        p.circle(u, TILT_Z, r + 0.002 + hood_wall)
        p.circle(u, TILT_Z, r + 0.002)
        p.close_sketch()
        p.extrude(hood_len, '"lens_hood_length"')
    p.envelope_mass(M["cameras_and_light"])
    return p


def lidar(sw):
    p = Part(sw, "lidar")
    z_center = DECK + L("lidar_z_above_deck")
    h = L("lidar_envelope_height")
    pl = p.plane("Top Plane", LID_TOP, "LidTop")
    p.disc(pl, L("lidar_x"), 0, L("lidar_spacer_diameter") / 2, z_center - h / 2 - LID_TOP,
           d_out_expr='"lidar_spacer_diameter"')
    pl2 = p.plane("Top Plane", z_center - h / 2, "LidarBase")
    # sensor as its own body (separate from the spacer puck) so its centre = the scan origin
    p.disc(pl2, L("lidar_x"), 0, L("lidar_envelope_diameter") / 2, h,
           d_out_expr='"lidar_envelope_diameter"', depth_expr='"lidar_envelope_height"', merge=False)
    p.envelope_mass(M["lidar"])
    return p


def imu(sw):
    p = Part(sw, "imu")
    x, y, z = L("imu_envelope_x"), L("imu_envelope_y"), L("imu_envelope_z")
    zc = GC + L("imu_z_above_chassis_bottom")
    pl = p.plane("Top Plane", zc - z / 2, "ImuBase")
    p.block(pl, L("imu_x"), L("imu_y"), x, y, z, '"imu_envelope_x"', '"imu_envelope_y"', '"imu_envelope_z"')
    p.envelope_mass(M["imu"])
    return p


def bumpers(sw):
    p = Part(sw, "bumpers")
    d, h, z0 = L("bumper_depth"), L("bumper_height"), L("bumper_bottom_above_floor")
    cl, cw = L("chassis_length"), L("chassis_width")
    pl = p.plane("Top Plane", z0, "BumperBottom")
    for sx in (1, -1):
        p.block(pl, sx * (cl / 2 + d / 2), 0, d, cw, h, depth_expr='"bumper_height"', merge=False)
    # hollow: ~3 mm ABS walls, open towards the chassis (removes the face that sits on the end wall)
    for sx in (1, -1):
        p.shell_face(L("bumper_wall"), (sx * cl / 2, z0 + h / 2, 0.0))
        p.drive(f"D1@Shell{1 if sx > 0 else 2}", '"bumper_wall"')
    p.material("ABS")
    return p


def ultrasonics(sw):
    """8 ultrasonic rangers: 3 on each bumper face, 1 on each side wall above the axle line."""
    p = Part(sw, "ultrasonic_array")
    w, dpt, h = L("ultrasonic_envelope_x"), L("ultrasonic_envelope_y"), L("ultrasonic_envelope_z")
    cl, cw, d = L("chassis_length"), L("chassis_width"), L("bumper_depth")
    zc = L("bumper_bottom_above_floor") + L("bumper_height") / 2
    pl = p.plane("Top Plane", zc - h / 2, "UsBase")
    for sx in (1, -1):
        for y in (-0.12, 0.0, 0.12):
            p.block(pl, sx * (cl / 2 + d + dpt / 2), y, dpt, w, h)
    pl2 = p.plane("Top Plane", GC + CH - 0.03 - h / 2, "UsSide")
    for sy in (1, -1):
        p.block(pl2, 0.0, sy * (cw / 2 + dpt / 2), w, dpt, h)
    p.envelope_mass(8 * M["ultrasonic"])
    return p


BUILDERS = (mast, pan_housing, tilt_yoke, head, lidar, imu, bumpers, ultrasonics)


def main(only=None):
    sw = connect()
    out = ROOT / "cad" / "exports" / "mast_report.json"
    report = json.loads(out.read_text()) if out.exists() else {}
    for build in BUILDERS:
        if only and build.__name__ not in only:
            continue
        p = build(sw)
        mp = p.save()
        report[p.name] = {"mass_kg": round(mp["mass_kg"], 3), "driven_dims": len(p.links)}
        print(p.name, report[p.name])
    out.write_text(json.dumps(report, indent=2))


if __name__ == "__main__":
    import sys
    main(sys.argv[1:] or None)
