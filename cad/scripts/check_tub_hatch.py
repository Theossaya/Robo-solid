"""Check which side wall has the battery hatch: compare outer side-wall face areas."""
from swlib import L, PARTS, connect, faces, get0, open_doc

sw = connect()
doc = open_doc(sw, PARTS / "chassis_tub.SLDPRT")
cw = L("chassis_width")
for f in faces(doc):
    box = list(get0(f, "GetBox"))
    zmin, zmax = box[2], box[5]
    if abs(zmax - zmin) < 1e-6 and abs(abs(zmin) - cw / 2) < 1e-4:     # outer side wall face
        side = "robot LEFT  (SW -Z)" if zmin < 0 else "robot RIGHT (SW +Z)"
        print(f"{side}: outer wall area {get0(f, 'GetArea') * 1e4:.1f} cm^2")
sw.CloseDoc(get0(doc, "GetTitle"))
