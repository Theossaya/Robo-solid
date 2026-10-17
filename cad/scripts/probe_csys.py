"""Probe: named coordinate system in an assembly from a 3D sketch (origin + X + Y lines)."""
import time

from swlib import ASM_TEMPLATE, connect, get0

sw = connect()
doc = sw.NewDocument(str(ASM_TEMPLATE), 0, 0, 0)
sk, fm = doc.SketchManager, doc.FeatureManager
sk.AddToDB = True
t = time.time()
sk.Insert3DSketch(True)
o = sk.CreatePoint(0.05, 0.02, 0.03)
lx = sk.CreateLine(0.05, 0.02, 0.03, 0.10, 0.02, 0.03)
ly = sk.CreateLine(0.05, 0.02, 0.03, 0.05, 0.02, -0.02)     # robot +y = SW -Z
sk.Insert3DSketch(True)
print("3D sketch", round(time.time() - t, 1), "s", flush=True)
doc.ClearSelection2(True)
sel = get0(doc, "SelectionManager")
d = get0(sel, "CreateSelectData")
d.Mark = 1; print("sel origin", o.Select4(False, d))
d.Mark = 2; print("sel x", lx.Select4(True, d))
d.Mark = 4; print("sel y", ly.Select4(True, d))
cs = fm.InsertCoordinateSystem(False, False, False)
print("InsertCoordinateSystem ->", cs)
if cs is not None:
    cs.Name = "CSYS_TEST"
    ext = doc.Extension
    xform = ext.GetCoordinateSystemTransformByName("CSYS_TEST")
    print("name", cs.Name, "transform", [round(v, 4) for v in xform.ArrayData] if xform else None)
sw.CloseDoc(get0(doc, "GetTitle"))
