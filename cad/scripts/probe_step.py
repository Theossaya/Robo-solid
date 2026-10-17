"""Step-by-step probe with progress markers (find the hanging API call)."""
import sys
import time

from swlib import NOTHING, Part, connect, get0

T0 = time.time()


def mark(msg):
    print(f"[{time.time() - T0:6.1f}s] {msg}", flush=True)


sw = connect()
mark("connected")
what = sys.argv[1] if len(sys.argv) > 1 else "front"
p = Part(sw, "probe_step")
mark("part created + equations linked")
if what == "front":
    p.sketch_on("Front Plane"); mark("sketch on Front")
    p.circle(0.10, 0.20, 0.01); mark("circle")
    p.close_sketch(); mark("closed sketch")
    p.extrude(0.01); mark("extruded")
    b = p.doc.GetPartBox(True); mark(f"bbox {[round(v * 1000, 1) for v in b]}")
elif what == "fillet":
    p.sketch_on("Top Plane"); mark("sketch on Top")
    segs = p.rect(0, 0, 0.2, 0.1); mark(f"rect {len(segs)} segs")
    lines = [s for s in segs if get0(s, "GetType") == 0 and not get0(s, "ConstructionGeometry")]
    mark(f"{len(lines)} side lines")
    p.doc.ClearSelection2(True)
    for i, s in enumerate(lines):
        pt = get0(s, "GetStartPoint2")
        pt.Select4(i > 0, NOTHING)
    mark("corner points selected")
    f = p.sk.CreateFillet(0.015, 1); mark(f"CreateFillet -> {f}")
    p.close_sketch(); mark("closed")
    p.extrude(0.01); mark("extruded")
    mp = get0(p.doc.Extension, "CreateMassProperty")
    mark(f"area {mp.Volume / 0.01 * 1e6:.1f} mm2 (20000 without fillets; 19807 with 4x R15)")
sw.CloseDoc(get0(p.doc, "GetTitle")); mark("closed doc")
