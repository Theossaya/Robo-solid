"""Rigid-chassis cross-axle (warp) wheel-load analysis, Stage 3 closure item 7.

Model: rigid chassis (heave z0, roll phi, pitch theta; small angles) on four tyres modelled as
unilateral linear springs (radial stiffness k; a tyre can push but not pull). Terrain under wheel i
is raised by h_i. Tyre deflection d_i = h_i - (z0 + phi*y_i - theta*x_i); F_i = k*max(d_i, 0).
Equilibrium: sum F_i = W, sum F_i*y_i = W*y_cg, sum F_i*x_i = W*x_cg. Solved with an active-set
loop (drop wheels that would pull, re-solve). Chassis torsional compliance is ignored (rigid), which
is conservative: a real welded tub twists a little and shares load better.

Cases: single wheel raised (FL) and diagonal pair raised (FL+RR) by 20 and 30 mm.
"""
import json

import numpy as np

from calculations import mass
from calculations.params import ROOT, load, val

WHEELS = ("FL", "FR", "RL", "RR")


def positions(p):
    L, B = p["geometry"]["wheelbase"], p["geometry"]["track_width"]
    return {"FL": (L / 2, B / 2), "FR": (L / 2, -B / 2), "RL": (-L / 2, B / 2), "RR": (-L / 2, -B / 2)}


def solve(p, h: dict, m: float, cg_xy=(0.0, 0.0), k=None):
    k = k or p["drivetrain"]["tyre_radial_stiffness"]
    W = m * val(p["environment"], "gravity")
    pos = positions(p)
    active = set(WHEELS)
    for _ in range(8):
        # unknowns q = [z0, phi, theta]; d_i = h_i - z0 - phi*y_i + theta*x_i
        A, b = np.zeros((3, 3)), np.zeros(3)
        for w in active:
            x, y = pos[w]
            row = np.array([-1.0, -y, x])          # d_i = h_i + row . q
            for j, mom in enumerate((1.0, y, x)):
                A[j] += k * mom * row
                b[j] += k * mom * h[w]
        rhs = np.array([W, W * cg_xy[1], W * cg_xy[0]]) - b
        q = np.linalg.solve(A, rhs)
        d = {w: h[w] + np.array([-1.0, -pos[w][1], pos[w][0]]) @ q for w in WHEELS}
        new_active = {w for w in WHEELS if d[w] > 0}
        if new_active == active:
            break
        if len(new_active) < 3:        # fewer than 3 contacts: statically unstable on this model
            new_active = set(sorted(WHEELS, key=lambda w: -d[w])[:3])
        active = new_active
    F = {w: k * max(d[w], 0.0) if w in active else 0.0 for w in WHEELS}
    return {"loads_N": F, "roll_deg": float(np.degrees(q[1])), "pitch_deg": float(np.degrees(q[2])),
            "lifted": [w for w in WHEELS if F[w] <= 1e-6]}


def main():
    p = load()
    cad = json.loads((ROOT / "cad" / "exports" / "assembly_report.json").read_text())
    configs = {
        "design (45.7 kg incl. payload + margin, CG at centre)": (mass.total(p), (0.0, 0.0)),
        "CAD empty robot (CAD mass and CG)": (cad["mass_kg_cad_empty"], (cad["cg_robot_m"]["x"], cad["cg_robot_m"]["y"])),
    }
    cases = {"flat": {}, "single FL +20 mm": {"FL": 0.020}, "single FL +30 mm": {"FL": 0.030},
             "diagonal FL+RR +20 mm": {"FL": 0.020, "RR": 0.020}, "diagonal FL+RR +30 mm": {"FL": 0.030, "RR": 0.030}}
    k_nom = p["drivetrain"]["tyre_radial_stiffness"]
    out = {"params_version": p["meta"]["version"], "tyre_stiffness_N_per_mm": k_nom / 1000,
           "assumption": "rigid chassis, unilateral linear tyre springs; terrain raise under named wheels", "results": {}}
    lines = []
    for cname, (m, cg) in configs.items():
        nominal = m * val(p["environment"], "gravity") / 4
        for case, raised in cases.items():
            h = {w: raised.get(w, 0.0) for w in WHEELS}
            for k in (k_nom / 2, k_nom, k_nom * 2):
                r = solve(p, h, m, cg, k)
                pct = {w: 100 * f / nominal for w, f in r["loads_N"].items()}
                key = f"{cname} | {case} | k={k / 1000:.0f} N/mm"
                out["results"][key] = {**r, "loads_pct_nominal": pct, "min_load_pct": min(pct.values()),
                                       "nominal_N": nominal}
                if k == k_nom:
                    lines.append(f"{cname[:28]:28s} {case:24s} " + " ".join(f"{w} {pct[w]:5.0f}%" for w in WHEELS)
                                 + f" | min {min(pct.values()):4.0f}% | lifted {r['lifted'] or '-'}")
    # Warp (single-wheel raise) at which the first wheel lifts off: bisection on the design config
    m_d, cg_d = configs["design (45.7 kg incl. payload + margin, CG at centre)"]
    out["lift_off_single_wheel_raise_mm"] = {}
    for k in (k_nom / 2, k_nom, k_nom * 2):
        lo, hi = 0.0, 0.1
        for _ in range(40):
            mid = (lo + hi) / 2
            r = solve(p, {w: (mid if w == "FL" else 0.0) for w in WHEELS}, m_d, cg_d, k)
            lo, hi = (lo, mid) if r["lifted"] else (mid, hi)
        out["lift_off_single_wheel_raise_mm"][f"k={k / 1000:.0f} N/mm"] = round(hi * 1000, 1)
    lines.append(f"lift-off threshold (single-wheel raise, design mass): {out['lift_off_single_wheel_raise_mm']}")
    (ROOT / "calculations" / "results" / "cross_axle.json").write_text(json.dumps(out, indent=2))
    print("\n".join(lines))
    sens = [(k, v["min_load_pct"]) for k, v in out["results"].items() if "design" in k and "diagonal FL+RR +20" in k]
    print("sensitivity (design, diagonal 20 mm):", [(k.split('|')[-1].strip(), round(v)) for k, v in sens])


if __name__ == "__main__":
    main()
