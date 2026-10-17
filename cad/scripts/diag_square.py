"""Experiment: does dimensioning both sides of a square rectangle break the Equations folder?"""
import pythoncom
from win32com.client import VARIANT

from swlib import Part, connect, get0


def eq_error(doc):
    doc.ForceRebuild3(False)
    feat = get0(doc, "FirstFeature")
    while feat is not None:
        if feat.Name == "Equations":
            return feat.GetErrorCode2(VARIANT(pythoncom.VT_BYREF | pythoncom.VT_BOOL, False))
        feat = get0(feat, "GetNextFeature")
    return "no Equations feature"


sw = connect()
for label, (w, h, cy, we, he) in {
    "square, both driven": (0.03, 0.03, 0.135, '"imu_envelope_x"', '"imu_envelope_y"'),
    "square, width only": (0.03, 0.03, 0.135, '"imu_envelope_x"', None),
    "non-square, both driven": (0.03, 0.031, 0.135, '"imu_envelope_x"', '"imu_envelope_z" + 19mm'),
}.items():
    p = Part(sw, "diag")
    p.sketch_on("Top Plane")
    segs = p.rect(0, cy, w, h)
    p.dim_rect(segs, we, he)
    p.close_sketch()
    p.extrude(0.012, '"imu_envelope_z"')
    print(f"{label}: Equations error code = {eq_error(p.doc)}; links {p.links}")
    sw.CloseDoc(get0(p.doc, "GetTitle"))
