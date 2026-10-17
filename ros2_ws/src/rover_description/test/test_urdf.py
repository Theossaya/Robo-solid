"""URDF consistency tests: xacro expands, check_urdf passes, and the model matches robot_params.yaml."""
import json
import math
import os
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

PKG = Path(__file__).resolve().parents[1]
REPO = Path(os.environ.get("ROVER_REPO", "/mnt/c/Users/Blue/Robo-solid"))
PARAMS = yaml.safe_load((REPO / "config" / "robot_params.yaml").read_text())


@pytest.fixture(scope="module")
def urdf(tmp_path_factory):
    out = tmp_path_factory.mktemp("urdf") / "rover.urdf"
    xml = subprocess.run(["xacro", str(PKG / "urdf" / "rover.urdf.xacro"), "controllers_file:=/dev/null"],
                         check=True, capture_output=True, text=True).stdout
    out.write_text(xml)
    return out


@pytest.fixture(scope="module")
def tree(urdf):
    return ET.parse(urdf).getroot()


def joint(tree, name):
    j = tree.find(f"joint[@name='{name}']")
    assert j is not None, name
    return j


def xyz(el):
    return [float(v) for v in el.find("origin").get("xyz").split()]


def test_check_urdf(urdf):
    r = subprocess.run(["check_urdf", str(urdf)], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    assert "Successfully Parsed" in r.stdout


def test_wheel_geometry_matches_params(tree):
    g = PARAMS["geometry"]
    for side, ys in (("left", 1), ("right", -1)):
        for fr, xs in (("front", 1), ("rear", -1)):
            x, y, z = xyz(joint(tree, f"{side}_{fr}_wheel_joint"))
            assert x == pytest.approx(xs * g["wheelbase"] / 2, abs=1e-6)
            assert y == pytest.approx(ys * g["track_width"] / 2, abs=1e-6)
            radius = float(tree.find(f"link[@name='{side}_{fr}_wheel']/collision/geometry/cylinder").get("radius"))
            assert radius == pytest.approx(g["wheel_diameter"] / 2, abs=1e-6)
            # wheel axle height above floor = radius (base_joint z + wheel joint z)
            base_z = xyz(joint(tree, "base_joint"))[2]
            assert base_z + z == pytest.approx(radius, abs=1e-6)


def test_total_mass_is_cad_mass(tree):
    """Stage 4: URDF inertials come from the CAD export (empty robot, no payload ballast)."""
    total = sum(float(m.get("value")) for m in tree.iter("mass"))
    cad = json.loads((REPO / "cad" / "exports" / "urdf_links.json").read_text())
    assert total == pytest.approx(cad["total_mass"], rel=1e-5)


def test_loaded_mass_within_budget():
    """payload:=true (Stage 1 spare payload) must not exceed the Stage 1 design mass budget."""
    xml = subprocess.run(["xacro", str(PKG / "urdf" / "rover.urdf.xacro"), "controllers_file:=/dev/null", "payload:=true"],
                         check=True, capture_output=True, text=True).stdout
    total = sum(float(m.get("value")) for m in ET.fromstring(xml).iter("mass"))
    budget = json.loads((REPO / "calculations" / "results" / "stage1_results.json").read_text())["mass_total_kg"]
    assert total <= budget, f"loaded URDF {total:.2f} kg > budget {budget:.2f} kg"


def test_pan_tilt_limits_match_requirements(tree):
    req = PARAMS["requirements"]
    for name, key in (("pan_joint", "pan_range_deg"), ("tilt_joint", "tilt_range_deg")):
        lim = joint(tree, name).find("limit")
        lo, hi = req[key]["value"]
        assert float(lim.get("lower")) == pytest.approx(math.radians(lo), abs=1e-5)
        assert float(lim.get("upper")) == pytest.approx(math.radians(hi), abs=1e-5)


def test_camera_axis_height(tree):
    z = (xyz(joint(tree, "base_joint"))[2] + xyz(joint(tree, "mast_joint"))[2]
         + xyz(joint(tree, "pan_joint"))[2] + xyz(joint(tree, "tilt_joint"))[2])
    assert z == pytest.approx(PARAMS["requirements"]["camera_axis_height"]["value"], abs=0.02)
