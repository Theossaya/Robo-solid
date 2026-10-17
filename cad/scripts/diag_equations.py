"""Print equations of a part whose Equations folder reports an error, with per-equation values."""
import sys

from swlib import PARTS, connect, get0, open_doc

sw = connect()
name = sys.argv[1]
# close it if a failed run left it open
doc = get0(sw, "GetFirstDocument")
while doc is not None:
    nxt = get0(doc, "GetNext")
    if (get0(doc, "GetPathName") or "").lower().endswith(f"\\{name}.sldprt"):
        sw.CloseDoc(get0(doc, "GetTitle"))
    doc = nxt
doc = open_doc(sw, PARTS / f"{name}.SLDPRT")
eq = get0(doc, "GetEquationMgr")
print("status", get0(eq, "Status"), "count", get0(eq, "GetCount"))
for i in range(get0(eq, "GetCount")):
    text = eq.Equation(i)
    try:
        v = eq.Value(i)
    except Exception as e:  # noqa: BLE001
        v = f"ERR {e}"
    if "imu" in text or text.startswith('"D') or not isinstance(v, float):
        print(i, text, "->", v)
sw.CloseDoc(get0(doc, "GetTitle"))
