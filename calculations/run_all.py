"""Run all Stage 1 calculations and write calculations/results/stage1_{results.json,report.md}.

Usage:  python -m calculations.run_all
"""
import json
import math
from datetime import date

from calculations import architecture, battery, drivetrain, mass, stability
from calculations.params import ROOT, load, val

OUT = ROOT / "calculations" / "results"


def ok(flag: bool) -> str:
    return "PASS" if flag else "**FAIL**"


def main() -> int:
    p = load()
    m = mass.total(p)
    res = {
        "date": str(date.today()),
        "params_version": p["meta"]["version"],
        "mass_breakdown_kg": mass.breakdown(p),
        "mass_total_kg": m,
        "load_cases": drivetrain.load_cases(p, m),
        "motor": drivetrain.motor_checks(p, m),
        "traction": drivetrain.traction_checks(p, m),
        "step_climb_limit_h_over_r": {"dry": drivetrain.step_climb_limit(val(p["environment"], "longitudinal_friction_coeff")),
                                      "damp": drivetrain.step_climb_limit(val(p["environment"], "longitudinal_friction_coeff") - 0.1)},
        "wheel_comparison": drivetrain.compare_wheels(p),
        "battery_sizing": battery.size(p),
        "battery_selected": battery.check_selected(p),
        "cg_height_m": stability.cg_height(p),
        "stability": stability.tip_analysis(p),
        "camera_height": stability.camera_height_check(p),
        "architecture": architecture.evaluate(),
        "architecture_sensitivity": architecture.sensitivity(),
    }
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "stage1_results.json").write_text(json.dumps(res, indent=2, default=str))
    (OUT / "stage1_report.md").write_text(report(p, res), encoding="utf-8")
    (ROOT / "docs" / "requirements.md").write_text(requirements_doc(p, res), encoding="utf-8")
    checks = [res["motor"]["all_ok"], res["traction"]["point_turn_ok"], res["traction"]["slope_start_ok"],
              res["traction"]["skid_steer_ratio_ok"], res["battery_selected"]["ok"],
              res["stability"]["all_ok"], res["camera_height"]["ok"],
              any(r["recommended"] and math.isclose(r["diameter_m"], p["geometry"]["wheel_diameter"])
                  for r in res["wheel_comparison"])]
    print(f"Stage 1: {sum(checks)}/{len(checks)} design checks pass; mass {m:.1f} kg")
    print(f"wrote {OUT / 'stage1_report.md'}")
    return 0 if all(checks) else 1


def report(p: dict, r: dict) -> str:
    g = p["geometry"]
    mot = r["motor"]
    bs, bsel = r["battery_sizing"], r["battery_selected"]
    st = r["stability"]
    L = [f"# Stage 1 — Sizing Report",
         f"*Generated {r['date']} by `calculations/run_all.py` from `config/robot_params.yaml` v{r['params_version']}. "
         "Do not edit by hand.*", "",
         "All values are **calculated design estimates**, not measured performance.", ""]

    L += ["## 1. Mass budget", "",
          f"Growth margin {p['mass_budget']['growth_margin']:.0%} on non-payload items; full {val(p['requirements'], 'payload_mass'):.0f} kg payload carried.", "",
          "| Item | kg |", "|---|---:|"]
    L += [f"| {k} | {v:.2f} |" for k, v in sorted(r["mass_breakdown_kg"].items(), key=lambda kv: -kv[1])]
    L += [f"| **Total (design mass)** | **{r['mass_total_kg']:.2f}** |", ""]

    L += ["## 2. Drivetrain", "",
          "### 2.1 Load cases (per wheel)", "",
          "| Case | Duty | Force N | Wheel torque N·m | Motor torque N·m | ×margin | Limit N·m | Result |",
          "|---|---|---:|---:|---:|---:|---:|---|"]
    for name, c in mot["cases"].items():
        duty = r["load_cases"][name]["duty"]
        L.append(f"| {name} | {duty} | {c['F_wheel_N']:.1f} | {c['T_wheel_Nm']:.2f} | {c['T_motor_Nm']:.3f} | "
                 f"{c['T_motor_with_margin_Nm']:.3f} | {c['limit_Nm']:.2f} | {ok(c['ok'])} |")
    pt = r["load_cases"]["point_turn"]
    L += ["", f"- **Point turn is the sizing case.** The skid-steer lateral friction moment is "
              f"{pt['turn_moment']:.1f} N·m, so each wheel needs {pt['F_wheel']:.1f} N, about "
              f"{pt['F_wheel'] / r['load_cases']['slope_steady']['F_wheel']:.1f}× the 10° slope climb.",
          f"- Repeated point turns, unmargined, against rated torque: "
          f"{mot['cases']['point_turn']['T_motor_Nm']:.3f} ≤ {p['drivetrain']['motor']['rated_torque']} N·m → {ok(mot['point_turn_sustained_ok'])}",
          f"- Speed: wheel {mot['wheel_rpm_at_max_speed']:.0f} rpm and motor {mot['motor_rpm_at_max_speed']:.0f} rpm at "
          f"{val(p['requirements'], 'max_speed')} m/s; top speed at rated rpm is {mot['top_speed_at_rated_rpm']:.2f} m/s → {ok(mot['speed_ok'])}",
          f"- Motor: {p['drivetrain']['motor']['class']}, gear ratio {p['drivetrain']['gear_ratio']:.0f}:1. "
          f"Peak mechanical power per wheel is only "
          f"{max(c['P_wheel_mech_W'] for c in mot['cases'].values()):.0f} W, so **torque, not power, sizes the motor**.", ""]

    t = r["traction"]
    L += ["### 2.2 Traction", "",
          f"- Available per wheel: {t['available_per_wheel_flat_N']:.1f} N on the flat and "
          f"{t['available_per_wheel_slope_N']:.1f} N on 10°.",
          f"- Point turn {ok(t['point_turn_ok'])}, slope start {ok(t['slope_start_ok'])}.",
          f"- Skid-steer feasibility: L/B = {t['skid_steer_ratio_L_over_B']:.3f} ≤ μ_long/μ_lat = "
          f"{t['skid_steer_ratio_limit']:.2f} → {ok(t['skid_steer_ratio_ok'])}", ""]

    sc = r["step_climb_limit_h_over_r"]
    L += ["### 2.3 Wheel diameter comparison", "",
          f"Step climbing (4WD, quasi-static): h/r ≤ 2μ²/(1+μ²) gives {sc['dry']:.3f} dry (μ=0.7) and {sc['damp']:.3f} damp (μ=0.6). "
          f"A 15 % margin is applied. Design step: {val(p['requirements'], 'step_height') * 1000:.0f} mm. Gear ratio is re-chosen per wheel for equal top speed.", "",
          "| D mm | Wheel kg | Robot kg | Gear ratio | Motor torque (turn) N·m | h/r | Step dry | Step damp | Length m | Fits | Pick |",
          "|---:|---:|---:|---:|---:|---:|---|---|---:|---|---|"]
    for w in r["wheel_comparison"]:
        L.append(f"| {w['diameter_m'] * 1000:.0f} | {w['wheel_mass_kg']:.2f} | {w['robot_mass_kg']:.1f} | {w['gear_ratio']:.1f} | "
                 f"{w['T_motor_turn_Nm']:.3f} | {w['step_h_over_r']:.3f} | {ok(w['step_ok_dry'])} | {ok(w['step_ok_damp'])} | "
                 f"{w['overall_length_m']:.3f} | {ok(w['length_ok'])} | {'**✔**' if w['recommended'] else ''} |")
    L += ["", "Rule: pick the smallest wheel that climbs the design step on damp floors and fits the length limit. "
              "Motor torque is nearly the same for every diameter, because the gear ratio scales with radius.", ""]

    bud = bsel["budget"]
    L += ["## 3. Power and battery", "",
          "| Phase | Time fraction | Wheel W | Electrical W (incl. margin) |", "|---|---:|---:|---:|"]
    for ph, v in bud["phases"].items():
        L.append(f"| {ph} | {v['fraction']:.2f} | {v['P_wheels_W']:.1f} | {v['P_elec_W']:.1f} |")
    L += ["", "| Hotel load | W |", "|---|---:|"]
    L += [f"| {k} | {v:.1f} |" for k, v in p["power"]["hotel_loads"].items()]
    L += ["", f"- Average power: hotel {bud['hotel_W']:.1f} W + drive {bud['drive_avg_W']:.1f} W = **{bud['total_avg_W']:.1f} W**. "
              f"Hotel loads dominate, so the computer and networking are the main levers for runtime.",
          f"- Mission energy ({val(p['requirements'], 'runtime'):.0f} h): {bud['mission_energy_Wh']:.0f} Wh. "
          f"Required nominal pack (25 % reserve, 90 % usable window, 85 % end-of-life): **{bud['required_nominal_Wh']:.0f} Wh**.",
          f"- Mass–energy iteration converged in {bs['iterations']} steps at {bs['converged_robot_mass_kg']:.1f} kg and "
          f"{bs['required_capacity_Ah']:.2f} Ah. Smallest standard pack: {bs['recommended_standard_Ah']} Ah.",
          f"- Selected: {p['battery']['chemistry']} {p['battery']['series_cells']}S {p['battery']['nominal_voltage']} V "
          f"{p['battery']['capacity_ah']:.0f} Ah = {bsel['pack_Wh']:.0f} Wh, {bsel['pack_mass_kg']:.2f} kg → {ok(bsel['ok'])}",
          f"- Runtime with a new pack (90 % usable): {bsel['runtime_new_pack_h']:.2f} h. Energy left at mission end on an aged pack: "
          f"{bsel['usable_energy_left_at_mission_end_aged']:.0%}.",
          f"- Current: highest mission-phase average {bsel['max_phase_avg_current_A']:.1f} A ({bsel['max_phase_avg_C']:.2f} C, "
          f"limit {p['battery']['max_continuous_c']} C) → {ok(bsel['continuous_current_ok'])}. Worst transient with all four motors at rated power: "
          f"{bsel['transient_all_motors_rated_W']:.0f} W = {bsel['transient_current_A']:.1f} A ({bsel['transient_C']:.2f} C, "
          f"limit {p['battery']['max_peak_c']} C pulse) → {ok(bsel['transient_current_ok'])}. "
          f"**BMS and main fuse must be rated ≥ {math.ceil(bsel['transient_current_A'] * 1.25 / 5) * 5:.0f} A.**",
          f"- LiFePO4 was chosen over NMC for thermal-runaway safety in an industrial setting, at about 30 % higher pack mass.", ""]

    L += ["## 4. Stability", "",
          f"CG height estimate: **{r['cg_height_m'] * 1000:.0f} mm** (from mass items at reference heights; replaced by CAD mass properties in Stage 4).", "",
          "| Axis | Half-base mm | Static tip angle | Margin on 10° slope |", "|---|---:|---:|---:|"]
    for ax in ("longitudinal", "lateral"):
        a = st[ax]
        L.append(f"| {ax} | {a['half_base_m'] * 1000:.0f} | {a['static_tip_angle_deg']:.1f}° | {a['margin_on_design_slope_deg']:.1f}° |")
    b = st["braking_downhill"]
    L += ["", f"- Emergency braking at {b['decel_mps2']} m/s² downhill on 10°: overturning/restoring = "
              f"{b['overturning_ratio']:.2f} → {ok(b['ok'])}. The limit before tipping is {b['max_decel_before_tip_mps2']:.1f} m/s².",
          f"- Slides before tipping (μ < half-base/h): {st['slides_before_tipping']}. On a hard stop the robot skids rather than rolls over.",
          f"- Camera axis height {r['camera_height']['camera_axis_m']:.3f} m (target {r['camera_height']['target_m']} m) → {ok(r['camera_height']['ok'])}", ""]

    L += ["## 5. Architecture trade", "",
          "| Option | Weighted score | Rationale |", "|---|---:|---|"]
    for a in r["architecture"]:
        L.append(f"| {a['option']} | {a['weighted_score']:.2f} | {a['rationale']} |")
    wins = {}
    for s in r["architecture_sensitivity"]:
        wins[s["winner"]] = wins.get(s["winner"], 0) + 1
    L += ["", "Weights: " + ", ".join(f"{k} {v:.2f}" for k, v in architecture.CRITERIA.items()) + ".", "",
          f"Sensitivity (each weight ±0.05, renormalised; {len(r['architecture_sensitivity'])} variants): "
          + ", ".join(f"{k} wins {v}" for k, v in sorted(wins.items(), key=lambda kv: -kv[1])) + ".", ""]
    return "\n".join(L) + "\n"


def requirements_doc(p: dict, r: dict) -> str:
    def rows(section: dict) -> list[str]:
        out = []
        for key, e in section.items():
            v = e["value"]
            v = " to ".join(str(x) for x in v) if isinstance(v, list) else v
            kind = {"R": "**Required**", "A": "Assumption"}[e["kind"]]
            out.append(f"| {key} | {v} | {e.get('unit', '')} | {kind} | {e.get('note', '')} |")
        return out

    g, d, b = p["geometry"], p["drivetrain"], p["battery"]
    L = ["# Requirements Specification — Autonomous Inspection Rover",
         f"*Generated from `config/robot_params.yaml` v{p['meta']['version']} ({p['meta']['status']}) by "
         "`python -m calculations.run_all`. Edit the YAML, not this file.*", "",
         "## 1. Mission",
         "Patrol an indoor or semi-structured oil & gas facility. Carry visual and thermal inspection sensors, "
         "stop at predefined inspection points, capture images of pipes and equipment, detect visible corrosion, "
         "record location and severity, and return results to an operator.", "",
         "**Scope:** a digital design and simulated robotic system. It is **not** a certified field robot and is "
         "**not** rated for hazardous areas (ATEX/IECEx). Every performance figure is a calculation or a simulation result.", "",
         "## 2. Mission requirements", "",
         "| ID | Value | Unit | Kind | Note |", "|---|---|---|---|---|", *rows(p["requirements"]), "",
         "## 3. Operating environment", "",
         "| ID | Value | Unit | Kind | Note |", "|---|---|---|---|---|", *rows(p["environment"]), "",
         "## 4. Resulting design baseline (Stage 1)", "",
         "| Parameter | Value | Basis |", "|---|---|---|",
         f"| Design mass | {r['mass_total_kg']:.1f} kg | mass budget, {p['mass_budget']['growth_margin']:.0%} growth margin |",
         f"| Drive | {d['layout']}, {d['driven_wheels']} driven wheels | architecture trade |",
         f"| Wheel | Ø{g['wheel_diameter'] * 1000:.0f} × {g['wheel_width'] * 1000:.0f} mm | step climbing on damp floor |",
         f"| Track / wheelbase | {g['track_width'] * 1000:.0f} / {g['wheelbase'] * 1000:.0f} mm | width limit, skid-steer L/B |",
         f"| Overall W × L | {(g['track_width'] + g['wheel_width']) * 1000:.0f} × "
         f"{(g['wheelbase'] + g['wheel_diameter'] + 2 * g['bumper_length']) * 1000:.0f} mm | envelope |",
         f"| Ground clearance | {g['ground_clearance'] * 1000:.0f} mm | requirement |",
         f"| Motor | {d['motor']['class']}, {d['gear_ratio']:.0f}:1 | point-turn torque |",
         f"| Battery | {b['chemistry']} {b['nominal_voltage']} V {b['capacity_ah']:.0f} Ah | 2 h + 25 % reserve, aged |",
         f"| CG height (estimate) | {r['cg_height_m'] * 1000:.0f} mm | mass items at reference heights |",
         f"| Camera axis | {r['camera_height']['camera_axis_m']:.2f} m | pipe-rack lower tier |", "",
         "## 5. Safety assumptions",
         "- Collision Monitor and bumpers stop the robot before contact; maximum speed near people is limited in the Nav2 configuration.",
         "- Emergency braking at 1 m/s² is stable on the design slope (see the Stage 1 report).",
         "- LiFePO4 chemistry, a BMS with overcurrent and temperature protection, and a fused main bus.",
         "- Hardware e-stop and remote stop over the network (simulated as a ROS topic).", "",
         "## 6. Verification",
         "Each requirement is verified by calculation (`calculations/`, Stage 1), CAD measurement (Stage 3–4), "
         "or simulation test (Stage 2, 5–7). Results are traced in `calculations/results/` and `results/`.", ""]
    return "\n".join(L)


if __name__ == "__main__":
    raise SystemExit(main())
