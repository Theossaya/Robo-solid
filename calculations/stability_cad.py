"""Stage 4: stability with the CAD centre of gravity (replaces the Stage 1 CG estimate).

Cases: empty robot (CAD mass properties) and fully loaded (CAD + Stage 1 spare payload on the deck,
same reference height as the Stage 1 estimate). Same tip/braking model as calculations/stability.py.
Writes calculations/results/stability_cad.json.
"""
import copy
import json

from calculations import stability
from calculations.params import ROOT, load


def cases(p):
    cad = json.loads((ROOT / "cad" / "exports" / "mass_properties.json").read_text())
    m0, cg0 = cad["mass_kg"], cad["cg_m"]
    mp = p["mass_budget"]["payload_allocation"]["spare_capacity"]
    ref, off = p["cg_estimate"]["heights"]["spare_capacity"]
    zp = stability.reference_heights(p)[ref] + off
    m1 = m0 + mp
    loaded = {"x": cg0["x"] * m0 / m1, "y": cg0["y"] * m0 / m1, "z": (cg0["z"] * m0 + zp * mp) / m1}
    return {"empty (CAD)": (m0, cg0), "loaded (CAD + spare payload)": (m1, loaded)}, cad["meta"]


def main():
    p = load()
    out = {"source": "cad/exports/mass_properties.json", "cases": {}}
    cs, meta = cases(p)
    out["cad_meta"] = {k: meta[k] for k in ("params_version", "timestamp")}
    for name, (m, cg) in cs.items():
        q = copy.deepcopy(p)
        q["cg_estimate"]["longitudinal_offset"] = cg["x"]
        q["cg_estimate"]["lateral_offset"] = cg["y"]
        r = stability.tip_analysis(q, h=cg["z"])
        out["cases"][name] = {"mass_kg": m, "cg_m": cg, **r}
        print(f"{name:32s} m={m:5.1f} kg CG=({cg['x'] * 1000:+.1f}, {cg['y'] * 1000:+.1f}, {cg['z'] * 1000:.1f}) mm | "
              f"tip long {r['longitudinal']['static_tip_angle_deg']:.1f} deg (margin {r['longitudinal']['margin_on_design_slope_deg']:.1f}) | "
              f"lat {r['lateral']['static_tip_angle_deg']:.1f} deg (margin {r['lateral']['margin_on_design_slope_deg']:.1f}) | "
              f"braking ratio {r['braking_downhill']['overturning_ratio']:.2f} | ok={r['all_ok']}")
    (ROOT / "calculations" / "results" / "stability_cad.json").write_text(json.dumps(out, indent=2))


if __name__ == "__main__":
    main()
