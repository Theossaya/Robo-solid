"""Stage 3: top assembly rover.SLDASM + ROS-frame coordinate systems + CAD data export.

Exports (cad/exports/):
  mass_properties.json  mass, CG, full inertia tensor (about CG, ROS axes), bbox, per-component mass/CG,
                        CSYS frame origins, CAD-measured geometry; with parameter version, SolidWorks
                        version, timestamp and git commit (+dirty flag).
Run (after all build_*.py):  run_sw.ps1 build_assembly.py
"""
import datetime as dt
import json
import subprocess

import numpy as np

from swlib import ASSEMBLIES, L, P, PARTS, ROOT, Assembly, close_all_parts, connect, get0, screenshot

TOP_DOWN = ("chassis_tub", "chassis_lid", "electronics_tray", "battery_pack", "electronics_box",
            "mast_tube", "pan_housing", "pan_rotor", "tilt_yoke", "sensor_head", "pt_cable", "lidar", "imu",
            "bumpers", "ultrasonic_array", "battery_hatch_cover", "battery_connector",
            # Stage 3 closure fittings
            "bumper_strips", "estop", "status_light", "handles", "antenna_mount", "charging_contacts",
            "lidar_guard", "cable_gland",
            # service access (A1, C)
            "access_panel", "lid_doubler", "lidar_bulkhead",
            # Stage 8 F4 (D-114)
            "mast_doubler")

# SolidWorks -> robot (ROS): x = X, y = -Z, z = Y
R_SW2ROS = np.array([[1.0, 0, 0], [0, 0, -1.0], [0, 1.0, 0]])


def ros_frames() -> dict:
    """Design positions of the ROS frames (same formulas as tools/gen_params.py -> xacro)."""
    gc, ch = L("ground_clearance"), L("chassis_height")
    deck = gc + ch
    wb, tr, r = L("wheelbase"), L("track_width"), L("wheel_radius")
    pan_z = deck + L("mast_height_above_deck")
    tilt_z = pan_z + L("tilt_axis_above_pan")
    mx = L("mast_x")
    f = {"CSYS_BASE_LINK": (0.0, 0.0, gc + ch / 2)}
    for name, sx, sy in (("LEFT_FRONT", 1, 1), ("LEFT_REAR", -1, 1), ("RIGHT_FRONT", 1, -1), ("RIGHT_REAR", -1, -1)):
        f[f"CSYS_WHEEL_{name}"] = (sx * wb / 2, sy * tr / 2, r)
    f["CSYS_LIDAR"] = (L("lidar_x"), 0.0, deck + L("lidar_z_above_deck"))
    f["CSYS_IMU"] = (L("imu_x"), L("imu_y"), gc + L("imu_z_above_chassis_bottom"))
    f["CSYS_PAN"] = (mx, 0.0, pan_z)
    f["CSYS_TILT"] = (mx, 0.0, tilt_z)
    f["CSYS_CAMERA"] = (mx + L("camera_x_on_head"), 0.0, tilt_z)
    return f


def robot_box(b):
    x1, y1, z1, x2, y2, z2 = b
    return {"x": [min(x1, x2), max(x1, x2)], "y": [min(-z1, -z2), max(-z1, -z2)], "z": [min(y1, y2), max(y1, y2)]}


def centre(b):
    return [(b["x"][0] + b["x"][1]) / 2, (b["y"][0] + b["y"][1]) / 2, (b["z"][0] + b["z"][1]) / 2]


def measured_geometry(a) -> dict:
    """Geometry measured from CAD bodies (independent of the CSYS), for the CAD<->Xacro tests."""
    comps = {get0(c, "Name2"): c for c in (a.doc.GetComponents(False) or [])}
    box = {n: robot_box(list(c.GetBox(False, False))) for n, c in comps.items()}
    wheels = {}
    for n, b in box.items():
        if n.endswith("/wheel-1"):
            c = centre(b)
            side = ("LEFT" if c[1] > 0 else "RIGHT") + "_" + ("FRONT" if c[0] > 0 else "REAR")
            wheels[side] = {"centre": c, "diameter": b["z"][1] - b["z"][0], "width": b["y"][1] - b["y"][0]}
    import pythoncom
    from win32com.client import VARIANT
    bodies = comps["lidar-1"].GetBodies3(0, VARIANT(pythoncom.VT_BYREF | pythoncom.VT_VARIANT, None)) or []
    lidar_bodies = [robot_box(list(get0(bd, "GetBodyBox"))) for bd in bodies]   # part space = assembly (fixed at origin)
    lidar_body = max(lidar_bodies, key=lambda b: b["x"][1] - b["x"][0])        # widest body = sensor, not spacer
    yoke, pan = box["tilt_yoke-1"], box["pan_housing-1"]
    tub = box["chassis_tub-1"]
    # head main body (the rear service cover is a separate body; the left gland makes the bbox asymmetric in y,
    # so the tilt-axis y comes from the symmetric yoke)
    hb = comps["sensor_head-1"].GetBodies3(0, VARIANT(pythoncom.VT_BYREF | pythoncom.VT_VARIANT, None)) or []
    head = max((robot_box(list(get0(b, "GetBodyBox"))) for b in hb), key=lambda b: b["x"][1] - b["x"][0])
    return {
        "wheels": wheels,
        "ground_clearance": tub["z"][0],
        "base_link": [centre(tub)[0], centre(tub)[1], (tub["z"][0] + tub["z"][1]) / 2],
        "lidar": centre(lidar_body),
        "imu": centre(box["imu-1"]),
        "pan": [centre(pan)[0], centre(pan)[1], pan["z"][0]],
        "tilt": [centre(yoke)[0], centre(yoke)[1], centre(head)[2]],
        "camera": [head["x"][0] + L("head_size_x"), centre(yoke)[1], centre(head)[2]],
    }


def git_info() -> dict:
    def run(*args):
        try:
            return subprocess.run(["git", *args], cwd=ROOT, capture_output=True, text=True, timeout=20).stdout.strip()
        except Exception:  # noqa: BLE001
            return ""
    return {"commit": run("rev-parse", "HEAD"), "dirty": bool(run("status", "--porcelain"))}


def mass_properties(a, sw) -> dict:
    mp = get0(a.doc.Extension, "CreateMassProperty")
    cog_sw = np.array(list(mp.CenterOfMass))
    L_sw = np.array(list(mp.GetMomentOfInertia(0))).reshape(3, 3)            # about CG, SW axes
    # SolidWorks reports products of inertia as +integral(xy dm); the inertia TENSOR (URDF convention) has
    # -integral(xy dm) off the diagonal (verified against a mesh-integrated tensor in export_urdf_links.py).
    I_sw = L_sw.copy()
    I_sw[~np.eye(3, dtype=bool)] *= -1
    I_ros = R_SW2ROS @ I_sw @ R_SW2ROS.T
    box = robot_box(list(a.doc.GetBox(0)))
    comps = []
    for c in a.doc.GetComponents(True) or []:
        try:
            cmp = get0(c, "GetModelDoc2")
            cm = get0(cmp.Extension, "CreateMassProperty")
            # component CG in assembly coords: apply the component transform
            t = list(c.Transform2.ArrayData)
            p = np.array(list(cm.CenterOfMass))
            Rm = np.array(t[:9]).reshape(3, 3)
            p_asm = p @ Rm + np.array(t[9:12])
            comps.append({"name": get0(c, "Name2"), "mass_kg": round(cm.Mass, 4),
                          "cg_robot_m": [round(v, 5) for v in R_SW2ROS @ p_asm]})
        except Exception as e:  # noqa: BLE001
            comps.append({"name": get0(c, "Name2"), "error": str(e)})
    cg = R_SW2ROS @ cog_sw
    return {
        "meta": {"params_version": P()["version"], "solidworks_version": get0(sw, "RevisionNumber"),
                 "timestamp": dt.datetime.now().astimezone().isoformat(timespec="seconds"),
                 "git": git_info(), "source": "cad/scripts/build_assembly.py", "frame": "robot/ROS (x fwd, y left, z up), origin on the floor under the wheelbase centre"},
        "mass_kg": mp.Mass,
        "cg_m": {"x": cg[0], "y": cg[1], "z": cg[2]},
        "cg_relative_to_base_link_m": {"x": cg[0], "y": cg[1], "z": cg[2] - (L("ground_clearance") + L("chassis_height") / 2)},
        "inertia_about_cg_kgm2": {"ixx": I_ros[0, 0], "iyy": I_ros[1, 1], "izz": I_ros[2, 2],
                                  "ixy": I_ros[0, 1], "ixz": I_ros[0, 2], "iyz": I_ros[1, 2],
                                  "convention": "tensor (URDF): off-diagonal = -integral(x*y dm), ROS axes"},
        "principal_moments_kgm2": sorted(np.linalg.eigvalsh(I_ros).tolist()),
        "bbox_m": box,
        "components": comps,
    }


def main():
    sw = connect()
    close_all_parts(sw)
    a = Assembly(sw, "rover")
    for name in TOP_DOWN:
        a.add(PARTS / f"{name}.SLDPRT")
    wb, tr, r = L("wheelbase"), L("track_width"), L("wheel_radius")
    placements = {"left_front": (wb / 2, -1, 0), "left_rear": (-wb / 2, -1, 0),
                  "right_front": (wb / 2, 1, 180), "right_rear": (-wb / 2, 1, 180)}
    for tag, (x, zsign, rot) in placements.items():
        a.add(ASSEMBLIES / "drive_module.SLDASM", (x, r, zsign * tr / 2), rot)
    a.rebuild()

    frames = ros_frames()
    for name, xyz in frames.items():
        a.add_csys(name, xyz)
    a.rebuild()

    data = mass_properties(a, sw)
    data["frames_csys"] = a.csys_positions(list(frames))
    data["frames_design"] = {k: list(v) for k, v in frames.items()}
    data["measured_geometry"] = measured_geometry(a)
    data["interferences"] = a.interference()
    data["screenshots"] = screenshot(a.doc, "rover", ("*Isometric", "*Front", "*Top", "*Right", "*Trimetric"))
    a.save()
    close_all_parts(sw)
    (ROOT / "cad" / "exports" / "mass_properties.json").write_text(json.dumps(data, indent=2))
    # keep the short assembly report used by earlier tools
    (ROOT / "cad" / "exports" / "assembly_report.json").write_text(json.dumps({
        "mass_kg_cad_empty": round(data["mass_kg"], 3),
        "budget_total_kg_with_payload_and_margin": round(P()["budget_total_kg"], 3),
        "cg_robot_m": {k: round(v, 4) for k, v in data["cg_m"].items()},
        "overall_robot_m": {"length_x": round(data["bbox_m"]["x"][1] - data["bbox_m"]["x"][0], 4),
                            "width_y": round(data["bbox_m"]["y"][1] - data["bbox_m"]["y"][0], 4),
                            "height_z": round(data["bbox_m"]["z"][1] - data["bbox_m"]["z"][0], 4)},
        "min_z_robot_m": round(data["bbox_m"]["z"][0], 4),
        "interferences": data["interferences"], "screenshots": data["screenshots"]}, indent=2))
    print(json.dumps({"mass_kg": round(data["mass_kg"], 3), "cg_m": {k: round(v, 4) for k, v in data["cg_m"].items()},
                      "frames_ok": all(v and v["axes_ok"] for v in data["frames_csys"].values()),
                      "interferences": data["interferences"]}, indent=1))


if __name__ == "__main__":
    main()
