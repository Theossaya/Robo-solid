"""CAD <-> Xacro consistency (Stage 3 closure item 6).

Compares the URDF generated from robot_params.yaml with cad/exports/mass_properties.json, which
build_assembly.py exports from SolidWorks:
  * frames_csys        named coordinate systems in the assembly (CSYS_*)
  * measured_geometry  positions/sizes measured from CAD bodies, independent of the CSYS
Tolerances: 0.5 mm for frames vs CSYS, 1.0 mm for frames vs measured bodies.
Mass / CG / inertia (Stage 4, hard checks): the URDF carries the CAD mass properties per link
(cad/exports/urdf_links.json); its composite mass, CG and inertia tensor must match the whole-assembly
values SolidWorks reports in mass_properties.json. Visual meshes must reproduce the CAD bounding box.
"""
import json
import math
import os
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest
import yaml

PKG = Path(__file__).resolve().parents[1]
REPO = Path(os.environ.get("ROVER_REPO", "/mnt/c/Users/Blue/Robo-solid"))
CAD = json.loads((REPO / "cad" / "exports" / "mass_properties.json").read_text())
PARAMS = yaml.safe_load((REPO / "config" / "robot_params.yaml").read_text())

FRAME_LINKS = {   # CAD coordinate system -> URDF link
    "CSYS_BASE_LINK": "base_link", "CSYS_LIDAR": "lidar_link", "CSYS_IMU": "imu_link",
    "CSYS_PAN": "pan_link", "CSYS_TILT": "head_link", "CSYS_CAMERA": "camera_link",
    "CSYS_WHEEL_LEFT_FRONT": "left_front_wheel", "CSYS_WHEEL_LEFT_REAR": "left_rear_wheel",
    "CSYS_WHEEL_RIGHT_FRONT": "right_front_wheel", "CSYS_WHEEL_RIGHT_REAR": "right_rear_wheel",
}
MEASURED = {"base_link": "base_link", "lidar_link": "lidar", "imu_link": "imu", "pan_link": "pan",
            "head_link": "tilt", "camera_link": "camera"}


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


@pytest.fixture(scope="module")
def urdf():
    xml = subprocess.run(["xacro", str(PKG / "urdf" / "rover.urdf.xacro"), "controllers_file:=/dev/null"],
                         check=True, capture_output=True, text=True).stdout
    return ET.fromstring(xml)


@pytest.fixture(scope="module")
def fk(urdf):
    """World pose (R, p) of every link at zero joint angles; world = base_footprint."""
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
        cache[link] = (R0 @ rpy_matrix(*rpy), p0 + R0 @ xyz)
        return cache[link]

    for link in [l.get("name") for l in urdf.findall("link")]:
        pose(link)
    return cache


def mm(v):
    return np.round(np.asarray(v) * 1000, 2)


@pytest.mark.parametrize("csys,link", sorted(FRAME_LINKS.items()))
def test_frame_matches_cad_csys(fk, csys, link):
    cad = CAD["frames_csys"][csys]
    assert cad is not None, f"{csys} missing in CAD"
    assert cad["axes_ok"], f"{csys} axes not aligned with ROS (x fwd, y left, z up)"
    d = np.linalg.norm(fk[link][1] - np.array(cad["xyz"]))
    assert d <= 0.0005, f"{link} URDF {mm(fk[link][1])} vs CAD {csys} {mm(cad['xyz'])} mm (|d| {d * 1000:.2f} mm)"


@pytest.mark.parametrize("link,key", sorted(MEASURED.items()))
def test_frame_matches_cad_geometry(fk, link, key):
    meas = np.array(CAD["measured_geometry"][key])
    d = np.linalg.norm(fk[link][1] - meas)
    assert d <= 0.001, f"{link} URDF {mm(fk[link][1])} vs CAD body {mm(meas)} mm (|d| {d * 1000:.2f} mm)"


def test_wheels_diameter_position(fk, urdf):
    wheels = CAD["measured_geometry"]["wheels"]
    for side, w in wheels.items():
        link = side.lower() + "_wheel"
        r = float(urdf.find(f"link[@name='{link}']/collision/geometry/cylinder").get("radius"))
        assert abs(2 * r - w["diameter"]) <= 0.0005, f"{link} diameter URDF {2 * r * 1000} vs CAD {w['diameter'] * 1000} mm"
        d = np.linalg.norm(fk[link][1] - np.array(w["centre"]))
        assert d <= 0.0005, f"{link} centre URDF {mm(fk[link][1])} vs CAD {mm(w['centre'])}"


def test_wheelbase_and_track(fk):
    w = {s: np.array(v["centre"]) for s, v in CAD["measured_geometry"]["wheels"].items()}
    cad_wb = w["LEFT_FRONT"][0] - w["LEFT_REAR"][0]
    cad_tr = w["LEFT_FRONT"][1] - w["RIGHT_FRONT"][1]
    urdf_wb = fk["left_front_wheel"][1][0] - fk["left_rear_wheel"][1][0]
    urdf_tr = fk["left_front_wheel"][1][1] - fk["right_front_wheel"][1][1]
    assert abs(cad_wb - urdf_wb) <= 0.0005 and abs(cad_wb - PARAMS["geometry"]["wheelbase"]) <= 0.0005
    assert abs(cad_tr - urdf_tr) <= 0.0005 and abs(cad_tr - PARAMS["geometry"]["track_width"]) <= 0.0005


def test_ground_clearance(fk, urdf):
    h = float(urdf.find("link[@name='base_link']/collision/geometry/box").get("size").split()[2])
    urdf_gc = fk["base_link"][1][2] - h / 2
    cad_gc = CAD["measured_geometry"]["ground_clearance"]
    assert abs(urdf_gc - cad_gc) <= 0.0005, f"URDF {urdf_gc * 1000:.1f} vs CAD {cad_gc * 1000:.1f} mm"


def urdf_mass_cg(urdf, fk):
    total, mom = 0.0, np.zeros(3)
    for link in urdf.findall("link"):
        inert = link.find("inertial")
        if inert is None:
            continue
        m = float(inert.find("mass").get("value"))
        o = inert.find("origin")
        xyz = np.array([float(v) for v in (o.get("xyz") or "0 0 0").split()]) if o is not None else np.zeros(3)
        R, p = fk[link.get("name")]
        total += m
        mom += m * (p + R @ xyz)
    return total, mom / total


def urdf_inertia(urdf, fk):
    """Composite inertia tensor about the composite CG (world/ROS axes) from the URDF link inertials."""
    m_tot, cg = urdf_mass_cg(urdf, fk)
    I = np.zeros((3, 3))
    for link in urdf.findall("link"):
        inert = link.find("inertial")
        if inert is None:
            continue
        m = float(inert.find("mass").get("value"))
        o = inert.find("origin")
        xyz = np.array([float(v) for v in (o.get("xyz") or "0 0 0").split()]) if o is not None else np.zeros(3)
        a = inert.find("inertia").attrib
        Il = np.array([[float(a["ixx"]), float(a["ixy"]), float(a["ixz"])],
                       [float(a["ixy"]), float(a["iyy"]), float(a["iyz"])],
                       [float(a["ixz"]), float(a["iyz"]), float(a["izz"])]])
        R, p = fk[link.get("name")]
        d = p + R @ xyz - cg
        I += R @ Il @ R.T + m * (d @ d * np.eye(3) - np.outer(d, d))
    return I


def test_total_mass_matches_cad(urdf, fk):
    m_urdf, _ = urdf_mass_cg(urdf, fk)
    assert abs(m_urdf - CAD["mass_kg"]) <= 0.001 * CAD["mass_kg"], f"URDF {m_urdf:.3f} kg vs CAD {CAD['mass_kg']:.3f} kg"


def test_cg_matches_cad(urdf, fk):
    _, cg = urdf_mass_cg(urdf, fk)
    cad = np.array([CAD["cg_m"][k] for k in "xyz"])
    assert np.linalg.norm(cg - cad) <= 0.001, f"URDF CG {mm(cg)} vs CAD CG {mm(cad)} mm"


def test_inertia_matches_cad(urdf, fk):
    I = urdf_inertia(urdf, fk)
    c = CAD["inertia_about_cg_kgm2"]
    Icad = np.array([[c["ixx"], c["ixy"], c["ixz"]], [c["ixy"], c["iyy"], c["iyz"]], [c["ixz"], c["iyz"], c["izz"]]])
    rel = np.linalg.norm(I - Icad) / np.linalg.norm(Icad)
    assert rel <= 0.01, f"URDF inertia\n{np.round(I, 4)}\nvs CAD (SolidWorks, about CG, ROS axes)\n{np.round(Icad, 4)}\nrel {rel:.2%}"


def test_meshes_reproduce_cad_bbox(urdf, fk):
    """Union of all link meshes placed by FK must match the CAD assembly bounding box (2 mm, coarse STL)."""
    import struct
    lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
    for link in urdf.findall("link"):
        m = link.find("visual/geometry/mesh")
        if m is None:
            continue
        path = PKG / "meshes" / m.get("filename").split("/")[-1]
        assert path.exists(), f"missing mesh {path}"
        data = path.read_bytes()
        n = struct.unpack_from("<I", data, 80)[0]
        v = np.frombuffer(data, dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]), count=n, offset=84)["v"]
        R, p = fk[link.get("name")]
        w = v.reshape(-1, 3).astype(float) @ R.T + p
        lo, hi = np.minimum(lo, w.min(0)), np.maximum(hi, w.max(0))
    b = CAD["bbox_m"]
    cad_lo = np.array([b["x"][0], b["y"][0], b["z"][0]])
    cad_hi = np.array([b["x"][1], b["y"][1], b["z"][1]])
    assert np.abs(lo - cad_lo).max() <= 0.002 and np.abs(hi - cad_hi).max() <= 0.002, \
        f"mesh bbox {mm(lo)}..{mm(hi)} vs CAD {mm(cad_lo)}..{mm(cad_hi)} mm"


def test_urdf_links_export_is_current():
    links = json.loads((REPO / "cad" / "exports" / "urdf_links.json").read_text())
    assert links["meta"]["params_version"] == PARAMS["meta"]["version"], "urdf_links.json stale vs robot_params.yaml"
    assert not links["meta"]["problems"], links["meta"]["problems"]
    assert abs(links["total_mass"] - CAD["mass_kg"]) <= 1e-6 * CAD["mass_kg"]


def test_cad_export_metadata():
    meta = CAD["meta"]
    assert meta["params_version"] == PARAMS["meta"]["version"], "CAD export is stale vs robot_params.yaml"
    for k in ("solidworks_version", "timestamp", "git"):
        assert meta.get(k), f"missing {k}"
