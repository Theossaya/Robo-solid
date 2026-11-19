"""Stage 8 post-processing: derived results from the recorded FEA and hand-calculation files (D-112 - D-116).

Usage:  python -m calculations.stage8_post   -> results/stage8/summary.json
Reads only results/stage8/ (rev0 = original design with F1, in results/stage8/rev0/; rev1 = after F3/F4):
  hand_calcs.json, fea_chassis_rev1.json (cases), fea_chassis_rev1_conv.json (local-refinement sweep),
  fea_housing.json, rev0/fea_chassis.json, rev0/fea_chassis_rev0x.json, rev0/fea_housing.json.
Derived here, with every input named:
  * mast read-out section: hand vs FEA, same stress component (axial stress SY) split into bending and axial parts
  * mast-top movement: absolute and relative to the tub frame, translation and rotation, rev0 vs rev1
  * first mast mode estimate f1 = sqrt(k / m_eff) / 2 pi from the KX / KY static stiffness (seats fixed); the FEA
    frequency study is not licensed here (fea_lib), so this is a single-degree-of-freedom estimate
  * camera stability at capture: head rotation after a normal stop, decayed over the aim settle time, against the
    pixel budget, for the assumed damping range
  * seat reactions vs the per-wheel hand loads (sprung part), and mesh-convergence verdicts
"""
import json
import math

from calculations import structures
from calculations.params import ROOT, load, val

R8 = ROOT / "results" / "stage8"


def rd(name):
    p = R8 / name
    return json.loads(p.read_text()) if p.exists() else None


def run_of(d, case, size=None):
    if not d:
        return None
    rs = [r for r in d["runs"] if r["case"] == case and (size is None or r["mesh"]["element_size_mm"] == size)]
    return rs[-1] if rs else None


def section_compare(h, fea, p):
    out = {}
    for lc in ("LC1", "LC2"):
        hm = h["mast"]["cases"][lc]
        r = run_of(fea, lc)
        if not r:
            continue
        s = r["mast_section"]
        out[lc] = {"hand_bending_mpa": hm["readout_section_bending_pa"] / 1e6,
                   "hand_axial_mpa": hm["readout_section_axial_pa"] / 1e6,
                   "hand_total_mpa": hm["readout_section_stress_pa"] / 1e6,
                   "fea_bending_mpa": s["bending_pa"] / 1e6, "fea_axial_mpa": s["axial_pa"] / 1e6,
                   "fea_sy_max_mpa": s["sy_max_pa"] / 1e6, "fea_sy_min_mpa": s["sy_min_pa"] / 1e6,
                   "fea_von_mises_max_mpa": s["von_mises_max_pa"] / 1e6,
                   "bending_ratio_fea_over_hand": s["bending_pa"] / hm["readout_section_bending_pa"],
                   "axial_ratio_fea_over_hand": s["axial_pa"] / hm["readout_section_axial_pa"],
                   "von_mises_over_sy_max": s["von_mises_max_pa"] / max(abs(s["sy_max_pa"]), abs(s["sy_min_pa"])),
                   "compressive_fibre_hand_mpa": -(hm["readout_section_bending_pa"] - hm["readout_section_axial_pa"]) / 1e6,
                   "compressive_fibre_fea_mpa": s["sy_min_pa"] / 1e6}
    # pure horizontal head force (KX / KY, no inertia): section moment = F * (arm above the section + head CG height)
    hm = h["mast"]
    arm = hm["tube_length_m"] - p["fea"]["mast_readout_above_weld"] + p["fea"]["head_mass_height"] / 2
    z = hm["section"]["z_m3"]
    for lc in ("KX", "KY"):
        r = run_of(fea, lc)
        if r:
            s = r["mast_section"]
            out[lc] = {"hand_bending_mpa": 100.0 * arm / z / 1e6, "fea_bending_mpa": s["bending_pa"] / 1e6,
                       "fea_axial_mpa": s["axial_pa"] / 1e6,
                       "bending_ratio_fea_over_hand": s["bending_pa"] / (100.0 * arm / z)}
    # pure vertical 1 g (G1): beam theory gives a uniform axial stress (no bending) at the section
    r = run_of(fea, "G1")
    if r:
        s = r["mast_section"]
        g = val(p["environment"], "gravity")
        m_up = hm["section"]["area_m2"] * (hm["tube_length_m"] - p["fea"]["mast_readout_above_weld"]) * 2700
        n_z = h["vertical_factor"]["n_z"]
        out["G1"] = {"hand_axial_mpa": -(hm["head_kg"] + m_up) * g / hm["section"]["area_m2"] / 1e6,
                     "fea_axial_mpa": s["axial_pa"] / 1e6, "fea_nonuniform_half_range_mpa": s["bending_pa"] / 1e6,
                     "scaled_to_n_z_mpa": s["bending_pa"] * n_z / 1e6}
    return out


def kin_table(fea, cases=("LC1", "LC2", "G1")):
    out = {}
    for lc in cases:
        r = run_of(fea, lc)
        if r:
            k = r["kinematics"]
            out[lc] = {key: k[key] for key in ("top_translation_mm", "top_rel_tub_translation_mm", "top_rotation_deg",
                                               "top_rel_tub_rotation_deg", "base_rel_tub_rotation_deg",
                                               "tube_bending_rotation_deg", "tub_rotation_deg")}
            out[lc]["max_resultant_displacement_mm"] = r["max_displacement_m"] * 1e3
    return out


def stiffness(fea, h, p):
    """KX / KY: 100 N on the head CG. Head translation (absolute = relative to the fixed seats) and rotation."""
    if not fea:
        return None
    m_eff = h["mast"]["head_kg"] + 0.24 * h["mast"]["tube_kg"]
    out = {"m_eff_kg": m_eff, "probe_force_n": 100.0}
    for lc, ax, rot in (("KX", 0, "pitch"), ("KY", 1, "roll")):
        r = run_of(fea, lc)
        if not r:
            continue
        k = r["kinematics"]
        u = abs(k["top_translation_mm"][ax]) / 1e3
        th = abs(k["top_rotation_deg"][rot])
        out[lc] = {"head_translation_mm": u * 1e3, "head_rotation_deg": th, "stiffness_n_per_m": 100.0 / u,
                   "rotation_deg_per_n": th / 100.0, "f1_estimate_hz": math.sqrt(100.0 / u / m_eff) / (2 * math.pi),
                   "relative_to_tub_mm": k["top_rel_tub_translation_mm"][ax],
                   "base_rotation_share": abs(k["base_rel_tub_rotation_deg"][rot]) / th if th else None}
    return out


def camera(stf, h, p):
    if not stf:
        return None
    cs = p["fea"]["camera_stability"]
    cam = h["camera"]
    a_stop = cs["stop_deceleration_mps2"]
    f_head = h["mast"]["head_kg"] * a_stop
    t_s = cam["aim_settle_s"]
    budget = cam["pixel_budget_deg"]
    out = {"stop_deceleration_mps2": a_stop, "settle_s": t_s, "budget_deg": budget, "axes": {}}
    for lc, name in (("KX", "pitch (stop while driving forward)"), ("KY", "roll")):
        s = stf.get(lc)
        if not s:
            continue
        th0 = s["rotation_deg_per_n"] * f_head
        res = {}
        for zeta in cs["damping_ratio"]:
            w = 2 * math.pi * s["f1_estimate_hz"]
            th = th0 * math.exp(-zeta * w * t_s)
            t_need = math.log(th0 / budget) / (zeta * w) if th0 > budget else 0.0
            res[f"zeta_{zeta}"] = {"residual_at_settle_deg": th, "time_to_budget_s": t_need, "meets": th <= budget}
        out["axes"][name] = {"initial_rotation_deg": th0, "f1_hz": s["f1_estimate_hz"], **res}
    out["note"] = ("single-mode estimate with the seats fixed; the robot's rigid-body modes on its tyres "
                   f"({cam['tyre_pitch_hz']:.1f} Hz pitch, {cam['tyre_roll_hz']:.1f} Hz roll, {cam['tyre_bounce_hz']:.1f} Hz "
                   "bounce) also move the camera and are not included; damping is assumed, not measured")
    return out


def reconcile(fea, h, p):
    """Seat reactions (robot z, N) vs the per-wheel hand loads. The FEA carries the sprung mass only; its total is
    recovered from the vertical reaction sum."""
    if not fea:
        return None
    g = val(p["environment"], "gravity")
    n_z = h["vertical_factor"]["n_z"]
    m_design = h["design_mass"]["design_kg"]
    out = {}
    for lc in ("LC1", "LC2"):
        r = run_of(fea, lc)
        if not r:
            continue
        seats = r["seat_reactions_robot_n"]
        fz = {w: v[2] for w, v in seats.items()}                   # support force on the model (fea_smoke: +100 N
                                                                    # reaction for a -100 N load): up = +z
        fz_sum = sum(fz.values())
        m_model = abs(r["reaction_sum_sw_n"][1]) / (n_z * g)
        unsprung = (m_design - m_model) / 4
        hand = (h.get("wheel_loads_n") or structures.wheel_loads(p, h["design_mass"], h["vertical_factor"], n_z))[lc]
        out[lc] = {"model_mass_kg": m_model, "unsprung_per_corner_kg": unsprung,
                   "fea_seat_fz_n": fz, "fea_seat_fz_sum_n": fz_sum,
                   "fea_plus_unsprung_n": {w: fz[w] + unsprung * n_z * g for w in fz},
                   "hand_wheel_load_n": {w: hand[w] for w in fz},
                   "ratio": {w: (fz[w] + unsprung * n_z * g) / hand[w] for w in fz},
                   "fea_seat_horizontal_n": {w: [seats[w][0], seats[w][1]] for w in seats},
                   # load transfer per wheel: front-rear (LC1) or left-right (LC2), FEA seats vs hand (ground contact)
                   "fea_transfer_per_wheel_n": ((fz["FL"] + fz["FR"] - fz["RL"] - fz["RR"]) / 4 if lc == "LC1"
                                                else (fz["FL"] + fz["RL"] - fz["FR"] - fz["RR"]) / 4),
                   "hand_transfer_per_wheel_n": (h.get("wheel_loads_n") or structures.wheel_loads(
                       p, h["design_mass"], h["vertical_factor"], n_z))["transfer_n"][f"{lc}_per_wheel"],
                   "note": ("the FEA fixes the four bearing bores: the horizontal inertia force is reacted at axle height "
                            "(not at the ground) and each clamped bore also carries moments, so the vertical split and "
                            "the load transfer differ from the per-wheel hand loads (ground contact on four tyres); the "
                            "totals agree. The hand per-wheel loads remain the design loads for wheel, shaft, bearing and "
                            "gearmotor")}
    return out


def convergence(fea, keys):
    """Change between the two finest meshes of the monitored results in a refinement sweep (same case)."""
    if not fea:
        return None
    # coarsest first: no local control, then decreasing control size
    runs = sorted(fea["runs"], key=lambda r: -min(r["mesh_controls_mm"].values()) if r["mesh_controls_mm"] else -1e9)
    lc1 = [r for r in runs if r["case"] == "LC1"]
    if len(lc1) < 2:
        return None
    vals = {}
    for k, getter in keys.items():
        seq = []
        for r in lc1:
            try:
                seq.append(getter(r))
            except (KeyError, TypeError):
                seq.append(None)
        vals[k] = seq
    out = {"controls_mm": [r["mesh_controls_mm"] for r in lc1], "nodes": [r["mesh"]["nodes"] for r in lc1],
           "values": vals, "change_last_step": {}}
    tol = load()["fea"]["mesh_convergence_tol"]
    for k, seq in vals.items():
        if None in seq[-2:]:
            continue
        ch = abs(seq[-1] - seq[-2]) / abs(seq[-2]) if seq[-2] else None
        out["change_last_step"][k] = {"change": ch, "converged": ch is not None and ch <= tol,
                                      "trend": "growing" if seq[-1] > seq[0] * (1 + tol) else "stable"}
    return out


REV1_CASES = ("fea_chassis_rev1_lc1.json", "fea_chassis_rev1_lc2.json", "fea_chassis_rev1_k.json",
              "fea_chassis_rev1_g1.json")
REV1_CONV = ("fea_chassis_rev1_lc1.json", "fea_chassis_rev1_c3.json", "fea_chassis_rev1_c2.json",
             "fea_chassis_rev1_c15.json")
# rev2 (D-116): bearing moved outboard + A1 opening corner radius. Only the cases the change can affect were rerun
# (LC1 with its refinement sweep, LC2, motor mount); KX/KY/G1 stiffness and the camera estimate are carried from rev1
REV2_CASES = ("fea_chassis_rev2_lc1.json", "fea_chassis_rev2_lc2.json")
REV2_CONV = ("fea_chassis_rev2_lc1.json", "fea_chassis_rev2_c3.json", "fea_chassis_rev2_c2.json")


def merged(names):
    """rev1 runs were made one case per call (D-114 run notes); merge the files that exist, keeping each run's source."""
    runs, used = [], []
    for n in names:
        d = rd(n)
        if d:
            used.append(f"results/stage8/{n}")
            runs += [dict(r, source_file=n) for r in d["runs"]]
    return ({"runs": runs, "files": used} if runs else None), used


def stress_table(rev0, rev1):
    """Peak von Mises per body (MPa) and the tub-seam maximum, rev0 vs rev1, for the cases both have (4.5 mm, no
    mesh controls for LC1/LC2). Peaks are reported as computed; singular ones are flagged in the gate document."""
    def pick(f, case):
        rs = [r for r in f["runs"] if r["case"] == case and not r.get("mesh_controls_mm")]
        return min(rs, key=lambda r: r["mesh"]["element_size_mm"]) if rs else None
    out = {}
    for case in ("LC1", "LC2", "G1", "KX", "KY"):
        a, b = pick(rev0, case), pick(rev1, case)
        if a is None or b is None:
            continue
        row = {}
        for n in sorted(set(a["bodies"]) | set(b["bodies"])):
            row[n] = [round(x["bodies"][n]["max_von_mises_pa"] / 1e6, 2) if n in x["bodies"] else None for x in (a, b)]
        row["tub_seam"] = [round(x["tub_seam_max_pa"] / 1e6, 2) for x in (a, b)]
        out[case] = {"mesh_mm": [a["mesh"]["element_size_mm"], b["mesh"]["element_size_mm"]], "mpa_rev0_rev1": row}
    return out


def bonded_doubler(p):
    """Bounds on the local bending stiffness of the lid at the mast base (per unit width, plate theory): the FEA
    bonds the doubler to the lid over its whole face (fully composite); a bolted plate with slip acts between the
    non-composite bound (stiffnesses add) and the composite one."""
    t_l = val(p["packaging"], "lid_thickness")
    t_d = p["packaging"]["mast_doubler"]["thickness"]
    comp, non = (t_l + t_d) ** 3 / t_l ** 3, (t_l ** 3 + t_d ** 3) / t_l ** 3
    return {"lid_m": t_l, "doubler_m": t_d, "composite_ratio": comp, "non_composite_ratio": non,
            "note": ("the FEA result (bonded) is the composite upper bound; the real joint is clamped only by the "
                     "mast-flange bolts, so its stiffness lies between the two ratios until a bolted-contact model or "
                     "a stiffness test qualifies it")}


def main() -> int:
    p, h = load(), rd("hand_calcs.json")
    rev0x = rd("rev0/fea_chassis_rev0x.json")
    rev1, used1 = merged(REV1_CASES)
    conv, usedc = merged(REV1_CONV)
    mp = lambda n: lambda r: r["bodies"][n]["max_von_mises_pa"] / 1e6  # noqa: E731
    keys = {"mast_section_vm_mpa": lambda r: r["mast_section"]["von_mises_max_pa"] / 1e6,
            "hot_spot_sy_mpa": lambda r: r["weld_hot_spot"]["hot_spot_sy_pa"] / 1e6,
            "hs04_sy_mpa": lambda r: r["weld_hot_spot"]["hs04"]["sy_max_pa"] / 1e6,
            "tub_seam_mpa": lambda r: r["tub_seam_max_pa"] / 1e6,
            "lid_peak_mpa": mp("lid"), "tub_peak_mpa": mp("tub"), "mast_flange_peak_mpa": mp("mast_flange"),
            "mast_weld_peak_mpa": mp("mast_weld"), "mast_doubler_peak_mpa": mp("mast_doubler"),
            "mast_top_rel_rotation_pitch_deg": lambda r: r["kinematics"]["top_rel_tub_rotation_deg"]["pitch"]}
    stf0, stf1 = stiffness(rev0x, h, p), stiffness(rev1, h, p)
    out = {"inputs": ["results/stage8/hand_calcs.json", "results/stage8/rev0/hand_calcs.json",
                      "results/stage8/rev0/fea_chassis_rev0x.json", *sorted(set(used1 + usedc)),
                      "results/stage8/fea_housing.json", "results/stage8/rev0/fea_housing.json"],
           "note": ("rev0 FEA loads used the rev0 design mass (39.83 kg, results/stage8/rev0/hand_calcs.json); rev1 "
                    "includes the 0.73 kg doubler (40.56 kg). The hand-calculation comparisons for rev0 use the rev1 "
                    "hand values (head and mast loads are unchanged by the doubler)"),
           "mast_section": {"rev0": section_compare(h, rev0x, p), "rev1": section_compare(h, rev1, p)},
           "kinematics": {"rev0": kin_table(rev0x), "rev1": kin_table(rev1)},
           "stiffness": {"rev0": stf0, "rev1": stf1},
           "camera": {"rev0": camera(stf0, h, p), "rev1": camera(stf1, h, p)},
           "reconciliation": {"rev0": reconcile(rev0x, rd("rev0/hand_calcs.json"), p),
                              "rev1": reconcile(rev1, rd("rev1/hand_calcs.json") or h, p)},
           "convergence_rev1": convergence(conv, keys),
           "stress_before_after": stress_table(rev0x, rev1),
           "bonded_doubler": bonded_doubler(p)}
    rev2, used2 = merged(REV2_CASES)
    conv2, usedc2 = merged(REV2_CONV)
    if rev2:
        out["inputs"] += sorted(set(used2 + usedc2)) + (["results/stage8/fea_housing_rev2.json"]
                                                        if rd("fea_housing_rev2.json") else [])
        out["rev2"] = {"note": ("D-116: 6202 moved outboard (support span 20.5 -> 28 mm) and an R10 corner radius on the "
                                "A1 lid opening; KX/KY/G1 not rerun (neither change touches the mast load path)"),
                       "stress_rev1_rev2": stress_table(rev1, rev2), "kinematics": kin_table(rev2),
                       "mast_section": section_compare(h, rev2, p), "reconciliation": reconcile(rev2, h, p),
                       "convergence": convergence(conv2, keys)}
    R8.mkdir(parents=True, exist_ok=True)
    (R8 / "summary.json").write_text(json.dumps(out, indent=2), encoding="utf-8", newline="\n")
    print("written", R8 / "summary.json")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
