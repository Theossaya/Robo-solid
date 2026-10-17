"""Stage 3: top assembly rover.SLDASM. Top-down parts at the origin, drive modules placed x4.

Run (after build_chassis / build_drive / build_mast):  run_sw.ps1 build_assembly.py
"""
import json

from swlib import ASSEMBLIES, L, P, PARTS, ROOT, Assembly, close_all_parts, connect, get0, screenshot

TOP_DOWN = ("chassis_tub", "chassis_lid", "electronics_tray", "battery_pack", "electronics_box",
            "mast_tube", "pan_housing", "tilt_yoke", "sensor_head", "lidar", "imu", "bumpers",
            "ultrasonic_array")


def main():
    sw = connect()
    a = Assembly(sw, "rover")
    for name in TOP_DOWN:
        a.add(PARTS / f"{name}.SLDPRT")
    wb, tr, r = L("wheelbase"), L("track_width"), L("wheel_radius")
    # robot y = -SolidWorks Z: left wheels at Z = -track/2 (module +Z already points inward)
    placements = {"left_front": (wb / 2, -1, 0), "left_rear": (-wb / 2, -1, 0),
                  "right_front": (wb / 2, 1, 180), "right_rear": (-wb / 2, 1, 180)}
    for tag, (x, zsign, rot) in placements.items():
        a.add(ASSEMBLIES / "drive_module.SLDASM", (x, r, zsign * tr / 2), rot)
    a.rebuild()

    mp = a.massprops()
    box = a.doc.GetBox(0)
    size = [abs(box[i + 3] - box[i]) for i in range(3)]
    cog = mp["cog_sw_m"]
    report = {
        "mass_kg_cad_empty": round(mp["mass_kg"], 3),
        "budget_total_kg_with_payload_and_margin": round(P()["budget_total_kg"], 3),
        "cg_robot_m": {"x": round(cog[0], 4), "y": round(-cog[2], 4), "z": round(cog[1], 4)},
        "overall_robot_m": {"length_x": round(size[0], 4), "width_y": round(size[2], 4), "height_z": round(size[1], 4)},
        "min_z_robot_m": round(box[1], 4),
        "interferences": a.interference(),
        "screenshots": screenshot(a.doc, "rover", ("*Isometric", "*Front", "*Top", "*Right", "*Trimetric")),
    }
    a.save()
    close_all_parts(sw)
    (ROOT / "cad" / "exports" / "assembly_report.json").write_text(json.dumps(report, indent=2))
    print(json.dumps({k: v for k, v in report.items() if k != "screenshots"}, indent=1))


if __name__ == "__main__":
    main()
