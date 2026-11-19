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
    # F3 (D-113): the tube slip-fits in the flange bore with a radial root gap and is joined by a fillet weld all round
    # on top (a separate body, so audits and the FEA see the weld); the tube end and the flange both bear on the lid
    gap, leg = L("mast_tube_flange_bore_gap"), L("mast_tube_weld_leg")
    ro = L("mast_tube_od") / 2
    p.disc(pl, MX, 0, L("mast_tube_base_flange_diameter") / 2, L("mast_tube_base_flange_thickness"),
           r_in=ro + gap, d_out_expr='"mast_tube_base_flange_diameter"',
           depth_expr='"mast_tube_base_flange_thickness"')
    p.disc(pl, MX, 0, ro, PAN_Z - LID_TOP, r_in=ro - L("mast_tube_wall"),
           d_out_expr='"mast_tube_od"', depth_expr='"mast_height_above_deck" - "lid_thickness"', merge=False)
    z_ft = LID_TOP + L("mast_tube_base_flange_thickness")
    p.sketch_on("Front Plane")                          # Front Plane sketch (u, v) = robot (x, z); tube axis u = MX
    p.polygon([(MX + ro, z_ft), (MX + ro + leg, z_ft), (MX + ro, z_ft + leg)])
    p.centerline((MX, z_ft - 0.01), (MX, z_ft + 0.02))
    p.close_sketch()
    p.revolve(merge=False)
    p.material("6061-T6 (SS)")
    return p


ROTOR_H = L("pan_housing_rotor_height")
CABLE_Z = PAN_Z + L("pan_housing_height") - L("pt_cable_diameter") / 2 - 0.002   # route R2: under the yoke plate
CABLE_Y_OUT = L("tilt_yoke_width") / 2 + L("pt_cable_diameter") / 2 + 0.004       # outside the left arm
PORT_Y = L("pan_housing_diameter") / 2 + L("pt_cable_port_length")                 # radial port face


def pan_housing(sw):
    """Fixed part of the pan stage (pan motor, slew bearing). The top ring rotates: see pan_rotor."""
    p = Part(sw, "pan_housing")
    pl = p.plane("Top Plane", PAN_Z, "PanAxis")
    p.disc(pl, MX, 0, L("pan_housing_diameter") / 2, L("pan_housing_height") - ROTOR_H,
           d_out_expr='"pan_housing_diameter"', depth_expr='"pan_housing_height" - "pan_housing_rotor_height"')
    p.envelope_mass(M["pan_tilt_drive"])
    return p


def pan_rotor(sw):
    """Rotating top ring of the pan stage (pans with the yoke) with the radial cable port on the left (P-002)."""
    p = Part(sw, "pan_rotor")
    pl = p.plane("Top Plane", PAN_Z + L("pan_housing_height") - ROTOR_H, "RotorBase")
    p.disc(pl, MX, 0, L("pan_housing_diameter") / 2, ROTOR_H, d_out_expr='"pan_housing_diameter"',
           depth_expr='"pan_housing_rotor_height"')
    # radial port: cylinder along +y from the ring surface (Front Plane normal = SW +Z = robot -y)
    pp = p.plane("Front Plane", -PORT_Y, "PortFace")
    p.disc(pp, MX, CABLE_Z, L("pt_cable_port_diameter") / 2, L("pt_cable_port_length"),
           d_out_expr='"pt_cable_port_diameter"', depth_expr='"pt_cable_port_length"')
    p.envelope_mass(M["pan_rotor"])
    return p


def tilt_yoke(sw):
    p = Part(sw, "tilt_yoke")
    t, w, ah = L("tilt_yoke_thickness"), L("tilt_yoke_width"), L("tilt_yoke_arm_height")
    base_z = PAN_Z + L("pan_housing_height")
    pl = p.plane("Top Plane", base_z, "YokeBase")
    p.block(pl, MX, 0, 0.070, w, t, depth_expr='"tilt_yoke_thickness"')
    for sy in (1, -1):
        p.block(pl, MX, sy * (w / 2 - t / 2), 0.060, t, ah)
    # P-002: cable bore on the tilt axis through the LEFT arm only (midplane cut centred on the arm)
    arm = p.plane("Front Plane", -(w / 2 - t / 2), "LeftArmMid")
    p.sketch_on(arm)
    c = p.circle(MX, TILT_Z, L("tilt_yoke_cable_bore") / 2)
    p.dim_circle(c, (MX, TILT_Z), L("tilt_yoke_cable_bore") / 2, '"tilt_yoke_cable_bore"')
    p.close_sketch()
    p.cut(t + 0.004, both=True)
    p.material("6061-T6 (SS)")
    return p


def head(sw):
    p = Part(sw, "sensor_head")
    hx, hy, hz = L("head_size_x"), L("head_size_y"), L("head_size_z")
    c = L("head_edge_chamfer")
    # P-001: x-z cross-section with the four tilt-axis-parallel edges chamfered, extruded symmetrically in y
    p.sketch_on("Front Plane")                       # Front Plane sketch (u, v) = robot (x, z)
    ax, az = hx / 2, hz / 2
    poly = [(ax, -az + c), (ax, az - c), (ax - c, az), (-ax + c, az), (-ax, az - c), (-ax, -az + c),
            (-ax + c, -az), (ax - c, -az)]
    for (u0, v0), (u1, v1) in zip(poly, poly[1:] + poly[:1]):
        p.sk.CreateLine(MX + u0, TILT_Z + v0, 0, MX + u1, TILT_Z + v1, 0)
    p.close_sketch()
    p.extrude(hy, '"head_size_y"', both=True)
    # P-002: axial cable gland on the left face, on the tilt axis
    gl = L("head_cable_gland_length")
    gp = p.plane("Front Plane", -(hy / 2 + gl), "GlandFace")
    p.disc(gp, MX, TILT_Z, L("head_cable_gland_diameter") / 2, gl, d_out_expr='"head_cable_gland_diameter"',
           depth_expr='"head_cable_gland_length"')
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
    # camera service cover on the rear face (separate body), 4x M3 clearance holes
    ct, ins, sh = L("head_rear_cover_thickness"), L("head_rear_cover_inset"), L("head_rear_cover_screw_hole")
    cw_, chh = hy - 2 * ins, hz - 2 * c - 2 * ins
    cp = p.plane("Right Plane", MX - hx / 2 - ct, "RearCover")
    p.block(cp, 0.0, TILT_Z, cw_, chh, ct, merge=False)
    p.sketch_on(p.plane("Right Plane", MX - hx / 2 - ct / 2, "RearCoverMid"))
    for su in (1, -1):
        for sv in (1, -1):
            p.circle(su * (cw_ / 2 - 0.008), TILT_Z + sv * (chh / 2 - 0.008), sh / 2)
    p.close_sketch()
    p.cut(ct, both=True)
    p.envelope_mass(M["cameras_and_light"])
    return p


def pt_cable(sw):
    """Camera-head harness, route R2 (P-002), modelled in the yoke frame at pan 0 / tilt 0:
    radial port -> under the yoke plate -> up the OUTSIDE of the left arm -> axial entry through the
    arm bore into the head gland. Clips: one under the plate, two on the arm. The >= 150 mm service
    loop outside the arm is flexible and is not modelled."""
    p = Part(sw, "pt_cable")
    r = L("pt_cable_diameter") / 2
    y_gland = L("head_size_y") / 2 + L("head_cable_gland_length")
    # S1: along +y under the plate, port face -> outside the arm
    s1 = p.plane("Front Plane", -CABLE_Y_OUT, "S1")
    p.disc(s1, MX, CABLE_Z, r, CABLE_Y_OUT - PORT_Y, d_out_expr='"pt_cable_diameter"')
    # S2: vertical up the outside of the left arm to the tilt axis
    s2 = p.plane("Top Plane", CABLE_Z, "S2")
    p.disc(s2, MX, CABLE_Y_OUT, r, TILT_Z - CABLE_Z)
    # S3: axial entry along the tilt axis, through the arm bore, to the head gland
    p.disc(s1, MX, TILT_Z, r, CABLE_Y_OUT - y_gland)
    # clips (separate bodies): under the plate at the arm root, and two on the arm's outer face
    cs, ctk = L("pt_cable_clip_size"), L("pt_cable_clip_thickness")
    plate_bottom = PAN_Z + L("pan_housing_height")
    under = p.plane("Top Plane", CABLE_Z + r, "ClipUnder")
    p.block(under, MX, L("tilt_yoke_width") / 2 - 0.006, cs, cs, plate_bottom - CABLE_Z - r, merge=False)
    arm_face = L("tilt_yoke_width") / 2
    for z in (TILT_Z - 0.060, TILT_Z - 0.025):
        cpl = p.plane("Top Plane", z - cs / 2, f"ClipArm{int(z * 1000)}")
        p.block(cpl, MX, arm_face + (CABLE_Y_OUT - r - arm_face) / 2, cs, CABLE_Y_OUT - r - arm_face, cs, merge=False)
    p.envelope_mass(M["pt_cable"])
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


BUILDERS = (mast, pan_housing, pan_rotor, tilt_yoke, head, pt_cable, lidar, imu, bumpers, ultrasonics)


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
