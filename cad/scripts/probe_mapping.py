"""Probe: sketch-plane -> model axis mapping, sketch fillet, and coordinate-system creation."""
import pythoncom
from win32com.client import VARIANT

from swlib import NOTHING, Part, connect, get0


def bbox(doc):
    b = doc.GetPartBox(True)
    return [round(v * 1000, 1) for v in b]


sw = connect()
for plane in ("Top Plane", "Right Plane", "Front Plane"):
    p = Part(sw, "probe_map")
    p.sketch_on(plane)
    p.circle(0.10, 0.20, 0.01)
    p.close_sketch()
    p.extrude(0.01)
    print(plane, "circle at sketch (u=100, v=200) mm -> model bbox [x1,y1,z1,x2,y2,z2] mm:", bbox(p.doc))
    sw.CloseDoc(get0(p.doc, "GetTitle"))

# Sketch fillet on a rectangle's corners
p = Part(sw, "probe_fillet")
p.sketch_on("Top Plane")
segs = p.rect(0, 0, 0.2, 0.1)
pts = []
for s in segs:
    if get0(s, "GetType") == 0 and not get0(s, "ConstructionGeometry"):
        pts.append(get0(s, "GetStartPoint2"))
p.doc.ClearSelection2(True)
for i, pt in enumerate(pts[:4]):
    pt.Select4(i > 0, NOTHING)
f = p.sk.CreateFillet(0.015, 1)
print("CreateFillet ->", f)
p.close_sketch()
p.extrude(0.01)
p.rebuild()
mp = get0(p.doc.Extension, "CreateMassProperty")
print("filleted plate area check (expect < 200x100 mm):", round(mp.Volume / 0.01 * 1e6, 1), "mm2 vs 20000")

# Coordinate system from a 3D sketch point + two lines (origin mark 1, X mark 2, Y mark 4)
p.doc.ClearSelection2(True)
p.sk.Insert3DSketch(True)
o = p.sk.CreatePoint(0.05, 0.02, 0.03)
lx = p.sk.CreateLine(0.05, 0.02, 0.03, 0.10, 0.02, 0.03)
ly = p.sk.CreateLine(0.05, 0.02, 0.03, 0.05, 0.02, -0.02)     # robot +y = SW -Z
p.sk.Insert3DSketch(True)
p.doc.ClearSelection2(True)
selmgr = get0(p.doc, "SelectionManager")
data = selmgr.CreateSelectData()
data.Mark = 1; o.Select4(False, data)
data.Mark = 2; lx.Select4(True, data)
data.Mark = 4; ly.Select4(True, data)
cs = p.fm.InsertCoordinateSystem(False, False, False)
print("InsertCoordinateSystem ->", cs, getattr(cs, "Name", None))
if cs is not None:
    cs.Name = "CSYS_TEST"
    print("renamed:", cs.Name)
sw.CloseDoc(get0(p.doc, "GetTitle"))
