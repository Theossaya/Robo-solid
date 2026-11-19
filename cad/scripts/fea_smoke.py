"""Stage 8 toolchain check (D-108): a scripted static study must reproduce beam theory before it is used on the rover.

Cantilever 300 x 20 (bending depth) x 10 mm, 6061-T6, fixed at one end:
  case F: 100 N transverse, uniform over the free end face: tip F L^3 / 3EI, mid-span stress F (L/2) c / I
  case G: body acceleration 100 g transverse (the inertia load used for the rover's masses): tip q L^4 / 8EI,
          mid-span stress q (L/2)^2 / 2 * c / I
  case R: remote load, 100 N transverse acting 0.1 m beyond the free end, rigidly coupled to the end face (force plus
          moment F e): tip F L^3 / 3EI + F e L^2 / 2EI, mid-span stress F (L/2 + e) c / I
Mid-span stress is read on the bonded interface of the two half-bars (the fixed face itself carries a local peak).
Pass: tip deflection within 3 %, mid-span peak von Mises within 5 % of beam theory.
Writes results/stage8/fea_smoke.json. Run: powershell -File cad/scripts/run_sw.ps1 fea_smoke.py
"""
import json

from fea_lib import FEA_MODELS, RESULTS, Study, face_at, fresh_solidworks, front_plane, simulation
from swlib import PART_TEMPLATE, Part, faces, get0

L_, H, B = 0.300, 0.020, 0.010          # length (X), depth (Y, bending), width (Z)
E, RHO = 69e9, 2700.0
I = B * H ** 3 / 12
ECC = 0.100                             # m, remote-load offset beyond the free end (case R)


def beam_theory():
    F, g100 = 100.0, 100 * 9.81
    q = RHO * B * H * g100
    c = H / 2
    return {"F": {"load": "100 N on the free end face", "tip_m": F * L_ ** 3 / (3 * E * I),
                  "midspan_stress_pa": F * (L_ / 2) * c / I},
            "G": {"load": "100 g body acceleration", "tip_m": q * L_ ** 4 / (8 * E * I),
                  "midspan_stress_pa": q * (L_ / 2) ** 2 / 2 * c / I},
            "R": {"load": f"100 N remote load {ECC} m beyond the free end",
                  "tip_m": F * L_ ** 3 / (3 * E * I) + F * ECC * L_ ** 2 / (2 * E * I),
                  "midspan_stress_pa": F * (L_ / 2 + ECC) * c / I}}


def build(sw):
    """Plain part (no equation links: not rover geometry), saved under cad/fea/. Bar along SW +X from x = 0."""
    p = Part.__new__(Part)
    p.sw, p.name = sw, "fea_smoke_cantilever"
    p.doc = sw.NewDocument(str(PART_TEMPLATE), 0, 0, 0)
    p.sk, p.fm = p.doc.SketchManager, p.doc.FeatureManager
    p.links, p.notes = [], []
    p.sk.AddToDB = True
    # two bodies (0..L/2, L/2..L): their bonded interface is the mid-span section, where the stress is read, and the
    # bonded multibody contact used for the rover's mass bodies is exercised too
    for x0, tag in ((0.0, None), (L_ / 2, "Mid")):
        p.sketch_on("Right Plane" if tag is None else p.plane("Right Plane", x0, tag))
        p.rect(0, 0, B, H)                  # Right Plane sketch (u, v): u along SW Z, v along SW Y
        p.close_sketch()
        p.extrude(L_ / 2, merge=False)
    p.material("6061-T6 (SS)")
    p.rebuild()
    return p.doc


def main():
    sw = fresh_solidworks()
    cw = simulation(sw)
    doc = build(sw)
    xs = sorted({round(c, 6) for f in faces(doc) for c in (get0(f, "GetBox")[0], get0(f, "GetBox")[3])})
    x0, x1 = xs[0], xs[-1]
    xfix, xfree = (x0, x1) if abs(x1) > abs(x0) else (x1, x0)
    xm = (x0 + x1) / 2
    doc.SaveAs3(str(FEA_MODELS / "fea_smoke_cantilever.SLDPRT"), 0, 1)
    mid = [face_at(doc, (xm, 0.0, 0.0))]
    out_bodies = len(doc.GetBodies2(0, True) or [])
    fixed, free = face_at(doc, (xfix, 0.0, 0.0)), face_at(doc, (xfree, 0.0, 0.0))
    theory = beam_theory()
    out = {"beam_theory": theory, "geometry_m": {"length": L_, "depth": H, "width": B}, "bodies": out_bodies,
           "cases": {}}
    for case in "FGR":
        st = Study(cw, f"smoke_{case}")
        st.fix([fixed])
        if case == "F":
            st.face_force([free], front_plane(doc), (0.0, -100.0, 0.0))
        elif case == "G":
            st.gravity(front_plane(doc), (0.0, -100 * 9.81, 0.0))
        else:
            st.remote_load([free], (xfree + ECC, 0.0, 0.0), force=(0.0, -100.0, 0.0), rigid=True)
        mesh = st.mesh(0.002)
        res = st.run()
        d = Study.peak_displacement(res)
        vals = Study.von_mises_on(res, mid)
        th = theory[case]
        c = {"mesh": mesh, "fea_tip_m": d["max_m"], "fea_peak_von_mises_pa": Study.peak_von_mises(res)["max_pa"],
             "midspan_nodes": len(vals), "fea_midspan_stress_pa": max(vals.values()),
             "reaction_sum_sw_n": Study.reactions(res)}
        c["tip_ratio"] = d["max_m"] / th["tip_m"]
        c["midspan_ratio"] = c["fea_midspan_stress_pa"] / th["midspan_stress_pa"]
        c["peak_over_root_theory"] = c["fea_peak_von_mises_pa"] / (th["midspan_stress_pa"] * (4 if case == "G" else 2))
        c["pass"] = abs(c["tip_ratio"] - 1) <= 0.03 and abs(c["midspan_ratio"] - 1) <= 0.05
        out["cases"][case] = c
    out["pass"] = all(c["pass"] for c in out["cases"].values())
    RESULTS.mkdir(parents=True, exist_ok=True)
    (RESULTS / "fea_smoke.json").write_text(json.dumps(out, indent=2), newline="\n")
    print(json.dumps(out, indent=2))
    sw.CloseDoc(get0(doc, "GetTitle"))


if __name__ == "__main__":
    main()
