"""Probe which equation-add variant works with a linked external equations file."""
import hashlib

import pythoncom
from win32com.client import VARIANT

from swlib import EQUATIONS, Part, connect, get0


def h():
    return hashlib.md5(EQUATIONS.read_bytes()).hexdigest()


sw = connect()
before = h()
p = Part(sw, "probe_eq")
p.sketch_on("Top Plane")
segs = p.rect(0, 0, 0.3, 0.2)
lines = [s for s in segs if not get0(s, "ConstructionGeometry")]
p.doc.ClearSelection2(True)
lines[0].Select4(False, VARIANT(pythoncom.VT_DISPATCH, None))
d = p.doc.AddDimension2(0, 0.15, 0)
name = "@".join(d.GetDimension2(0).FullName.split("@")[:2])
p.close_sketch()
print("dim", name, "linked:", p.eq.LinkToFile, "count", get0(p.eq, "GetCount"))
eq = f'"{name}" = "chassis_length"'
tries = {
    "Add3 all-configs empty": lambda: p.eq.Add3(-1, eq, True, 2, VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_BSTR, [])),
    "Add3 this-config None": lambda: p.eq.Add3(-1, eq, True, 1, None),
    "Add2": lambda: p.eq.Add2(-1, eq, True),
}
for k, fn in tries.items():
    try:
        r = fn()
    except Exception as e:  # noqa: BLE001
        r = f"EXC {e}"
    print(k, "->", r, "count", get0(p.eq, "GetCount"))
    if isinstance(r, int) and r >= 0:
        break
p.rebuild()
box = p.doc.GetPartBox(True)
print("bbox X mm", round(abs(box[3] - box[0]) * 1000, 1) if box else None)
print("equations.txt unchanged:", h() == before)
# Variant 2: unlink, add, relink
p.eq.LinkToFile = False
r = p.eq.Add3(-1, eq, True, 2, VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_BSTR, []))
print("unlinked Add3 ->", r)
sw.CloseDoc(get0(p.doc, "GetTitle"))
print("equations.txt unchanged at end:", h() == before)
