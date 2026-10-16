"""Stage 0 smoke test for the SolidWorks API (pywin32/COM).

Connects to SolidWorks, loads the Simulation and Motion add-ins, builds a
100 x 50 x 20 mm 6061 block, checks its mass against the hand calculation,
exports SLDPRT/STEP/STL, then closes the document.

Run:  .venv\\Scripts\\python cad\\scripts\\sw_smoke_test.py
"""
import json
import sys
from pathlib import Path

import pythoncom
import win32com.client
from win32com.client import VARIANT

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "cad" / "exports" / "smoke_test"
SW_DIR = Path(r"C:\Program Files\SOLIDWORKS Corp\SOLIDWORKS")
ADDINS = {
    "Simulation": SW_DIR / "Simulation" / "cosworks.dll",
    "Motion": SW_DIR / "cmotionsw.dll",
}
SW_DEFAULT_TEMPLATE_PART = 8   # swUserPreferenceStringValue_e.swDefaultTemplatePart
# No default Part.prtdot on this install; the MBD template ships with SW 2026.
PART_TEMPLATE_FALLBACK = Path(
    r"C:\ProgramData\SOLIDWORKS\SOLIDWORKS 2026\templates\MBD\part 0251mm to 1000mm.prtdot")
L, W, H = 0.100, 0.050, 0.020  # m
RHO_6061 = 2700.0              # kg/m^3


def get0(obj, name):
    """Late-bound COM returns zero-argument methods as values; handle both."""
    attr = getattr(obj, name)
    if isinstance(attr, win32com.client.CDispatch) or not callable(attr):
        return attr
    return attr()


def main() -> int:
    report: dict = {}
    sw = win32com.client.Dispatch("SldWorks.Application")
    sw.Visible = True
    report["revision"] = get0(sw, "RevisionNumber")

    # LoadAddIn: 0 = loaded, 2 = already loaded, <0 = failure
    report["addins"] = {name: sw.LoadAddIn(str(path)) for name, path in ADDINS.items()}

    template = sw.GetUserPreferenceStringValue(SW_DEFAULT_TEMPLATE_PART)
    if not template or not Path(template).exists():
        template = str(PART_TEMPLATE_FALLBACK)
    report["template"] = template
    doc = sw.NewDocument(template, 0, 0, 0)
    if doc is None:
        print("FAIL: could not create part (template: %r)" % template)
        return 1

    nothing = VARIANT(pythoncom.VT_DISPATCH, None)
    doc.Extension.SelectByID2("Front Plane", "PLANE", 0, 0, 0, False, 0, nothing, 0)
    doc.SketchManager.InsertSketch(True)
    doc.SketchManager.CreateCenterRectangle(0, 0, 0, L / 2, W / 2, 0)
    doc.SketchManager.InsertSketch(True)
    feat = doc.FeatureManager.FeatureExtrusion3(
        True, False, False, 0, 0, H, 0.0, False, False, False, False,
        0.0, 0.0, False, False, False, False, True, True, True, 0, 0, False)
    report["extrude_ok"] = feat is not None

    doc.SetMaterialPropertyName2("", "SOLIDWORKS Materials", "6061 Alloy")
    mp = get0(doc.Extension, "CreateMassProperty")
    mass = mp.Mass
    expected = L * W * H * RHO_6061
    report["mass_kg"] = round(mass, 5)
    report["mass_expected_kg"] = round(expected, 5)
    report["mass_ok"] = abs(mass - expected) / expected < 0.01
    report["cog_m"] = [round(c, 6) for c in mp.CenterOfMass]

    OUT.mkdir(parents=True, exist_ok=True)
    report["save"] = {}
    for ext in ("SLDPRT", "STEP", "STL"):
        path = OUT / f"smoke_block.{ext}"
        report["save"][ext] = doc.SaveAs3(str(path), 0, 1) == 0 and path.exists()

    sw.CloseDoc(get0(doc, "GetTitle"))
    (OUT / "report.json").write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))

    ok = report["extrude_ok"] and report["mass_ok"] and all(report["save"].values())
    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
