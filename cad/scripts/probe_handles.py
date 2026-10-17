"""Debug: rectangles for the handle legs, and face selection by geometry for shelling."""
from swlib import NOTHING, Part, connect, faces, get0

sw = connect()
p = Part(sw, "probe_h", uses="")
pl = p.plane("Top Plane", 0.214, "HB")
for cx, cy, w, h in ((0.314, 0.064, 0.028, 0.012), (0.314, -0.064, 0.028, 0.012), (0.2, 0.0, 0.05, 0.03)):
    p.sketch_on(pl)
    segs = p.rect(cx, cy, w, h)
    print((cx, cy, w, h), "segs:", len(segs), [get0(s, "GetType") for s in segs])
    p.close_sketch()
    if segs:
        p.extrude(0.012, merge=False)
# face search on the last block: x = 0.175 face
for f in faces(p.doc):
    b = list(get0(f, "GetBox"))
    if abs(b[0] - b[3]) < 1e-7 and abs(b[0] - 0.175) < 1e-6:
        print("found face at x=0.175; Select4 ->", f.Select4(False, NOTHING) if hasattr(f, "Select4") else "no Select4")
sw.CloseDoc(get0(p.doc, "GetTitle"))
