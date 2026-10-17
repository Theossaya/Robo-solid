"""Stage 4 review: exact CAD <-> URDF deviations behind each consistency check, plus URDF link poses.
Writes results/stage4/consistency_metrics.json. Run in WSL with the ROS env sourced."""
import json
import os
import struct
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

REPO = Path(os.environ.get("ROVER_REPO", "/mnt/c/Users/Blue/Robo-solid"))
sys.path.insert(0, str(REPO / "ros2_ws/src/rover_description/test"))
import test_cad_consistency as t  # noqa: E402  (reuses the test's FK / composite helpers)

PKG = REPO / "ros2_ws/src/rover_description"


def urdf_tree(payload=False):
    xml = subprocess.run(["xacro", str(PKG / "urdf/rover.urdf.xacro"), "controllers_file:=/dev/null",
                          f"payload:={'true' if payload else 'false'}"], check=True, capture_output=True, text=True).stdout
    return ET.fromstring(xml)


def fk_of(urdf):
    gen = t.fk.__wrapped__ if hasattr(t.fk, "__wrapped__") else None
    joints = {j.find("child").get("link"): j for j in urdf.findall("joint")}
    cache = {"base_footprint": (np.eye(3), np.zeros(3))}

    def pose(link):
        if link in cache:
            return cache[link]
        j = joints[link]
        R0, p0 = pose(j.find("parent").get("link"))
        o = j.find("origin")
        xyz = np.array([float(v) for v in (o.get("xyz") or "0 0 0").split()]) if o is not None else np.zeros(3)
        rpy = [float(v) for v in (o.get("rpy") or "0 0 0").split()] if o is not None else [0, 0, 0]
        cache[link] = (R0 @ t.rpy_matrix(*rpy), p0 + R0 @ xyz)
        return cache[link]

    for l in urdf.findall("link"):
        pose(l.get("name"))
    return cache


def main():
    cad = t.CAD
    urdf = urdf_tree()
    fk = fk_of(urdf)
    out = {"frames_vs_csys_mm": {}, "frames_vs_bodies_mm": {}}
    for csys, link in t.FRAME_LINKS.items():
        out["frames_vs_csys_mm"][link] = float(np.linalg.norm(fk[link][1] - np.array(cad["frames_csys"][csys]["xyz"])) * 1000)
    for link, key in t.MEASURED.items():
        out["frames_vs_bodies_mm"][link] = float(np.linalg.norm(fk[link][1] - np.array(cad["measured_geometry"][key])) * 1000)
    m, cg = t.urdf_mass_cg(urdf, fk)
    I = t.urdf_inertia(urdf, fk)
    c = cad["inertia_about_cg_kgm2"]
    Icad = np.array([[c["ixx"], c["ixy"], c["ixz"]], [c["ixy"], c["iyy"], c["iyz"]], [c["ixz"], c["iyz"], c["izz"]]])
    cadcg = np.array([cad["cg_m"][k] for k in "xyz"])
    out["mass"] = {"urdf": m, "cad": cad["mass_kg"], "rel_err": abs(m - cad["mass_kg"]) / cad["mass_kg"]}
    out["cg"] = {"urdf_mm": (cg * 1000).tolist(), "cad_mm": (cadcg * 1000).tolist(), "err_mm": float(np.linalg.norm(cg - cadcg) * 1000)}
    out["inertia"] = {"urdf": I.tolist(), "cad": Icad.tolist(), "rel_frobenius": float(np.linalg.norm(I - Icad) / np.linalg.norm(Icad)),
                      "principal_urdf": sorted(np.linalg.eigvalsh(I).tolist()), "principal_cad": sorted(np.linalg.eigvalsh(Icad).tolist())}
    lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
    for link in urdf.findall("link"):
        mm = link.find("visual/geometry/mesh")
        if mm is None:
            continue
        data = (PKG / "meshes" / mm.get("filename").split("/")[-1]).read_bytes()
        n = struct.unpack_from("<I", data, 80)[0]
        v = np.frombuffer(data, dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]), count=n, offset=84)["v"]
        R, p = fk[link.get("name")]
        w = v.reshape(-1, 3).astype(float) @ R.T + p
        lo, hi = np.minimum(lo, w.min(0)), np.maximum(hi, w.max(0))
    b = cad["bbox_m"]
    out["mesh_bbox_err_mm"] = float(max(np.abs(lo - [b["x"][0], b["y"][0], b["z"][0]]).max(),
                                        np.abs(hi - [b["x"][1], b["y"][1], b["z"][1]]).max()) * 1000)
    ul = urdf_tree(payload=True)
    ml, cgl = t.urdf_mass_cg(ul, fk_of(ul))
    out["loaded"] = {"mass": ml, "cg_mm": (cgl * 1000).tolist()}
    out["link_poses"] = {name: fk[name][1].tolist() for name in
                         ("base_link", "left_front_wheel", "left_rear_wheel", "right_front_wheel", "right_rear_wheel",
                          "mast_link", "pan_link", "head_link")}
    path = REPO / "results/stage4/consistency_metrics.json"
    path.write_text(json.dumps(out, indent=2))
    print(json.dumps({k: v for k, v in out.items() if k not in ("link_poses",)}, indent=1))


if __name__ == "__main__":
    main()
