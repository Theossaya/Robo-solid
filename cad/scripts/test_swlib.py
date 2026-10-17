"""Probe: equations link, driven sketch/feature dims, rebuild, bbox. Closes without saving."""
import json

from swlib import L, Part, connect, get0


def main():
    sw = connect()
    p = Part(sw, "probe")
    eq = p.eq
    n = eq.GetCount
    n = get0(eq, "GetCount")
    globals_ = [eq.Equation(i) for i in range(n)]
    print("equations after link:", n, globals_[:3])

    p.sketch_on("Top Plane")
    segs = p.rect(0, 0, 0.3, 0.2)
    print("rect segs:", len(segs), [get0(s, "GetType") for s in segs])
    p.dim_rect(segs, '"chassis_length"', '"chassis_width"')
    sk = p.close_sketch()
    f = p.extrude(0.1, '"chassis_height"')
    p.rebuild()
    box = p.doc.GetPartBox(True)
    size = [round(abs(box[i + 3] - box[i]) * 1000, 1) for i in range(3)]
    print("sketch", sk, "feature", f.Name, "bbox mm (X,Y,Z):", size,
          "expected", [L("chassis_length") * 1000, L("chassis_height") * 1000, L("chassis_width") * 1000])
    print("links:", json.dumps(p.links, indent=1))
    sw.CloseDoc(get0(p.doc, "GetTitle"))


if __name__ == "__main__":
    main()
