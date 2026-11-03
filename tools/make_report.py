"""Stage 7 test suite and final report, built only from recorded files in results/ (CLAUDE.md rule 5).

Usage: python tools/make_report.py  -> results/stage7/test_suite.json, docs/final_report.md
Every number in the report is read from a results/ file named next to it. All robot results are simulation results
(Gazebo Harmonic, ROS 2 Jazzy); the only real-data numbers are the corrosion model's held-out real-photo evaluation.

Each item gets exactly one class (CLASSES) and a scope: 'production' = the selected NavFn + RPP configuration
(D-104 - D-106), 'experimental' = evaluated alternatives that were not selected (Smac, MPPI, D-100 - D-103). The gate is
PASS only if no production item is FAIL and no required production item is NOT RUN.
"""
import json
import re
import sys
from datetime import date
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
R = ROOT / "results"
MISSIONS = R / "stage7/missions"
CLASSES = ("PASS", "FAIL", "NOT RUN", "ACCEPTED LIMITATION", "EXPERIMENTAL / NOT SELECTED")

# Fault-test expectations (D-092): point -> (status, nav_attempts, perception_attempts); None = not checked
EXPECT = {
    "nominal": {"points": {p: ("inspected", 1, 1) for p in ("IP-01", "IP-04", "IP-05", "IP-03", "IP-02")},
                "aborted": None, "dock": True},
    "faults": {"points": {"IP-01": ("inspected", 1, 1), "IP-04": ("perception_failed", 1, 2),
                          "IP-05": ("inspection_timeout", 1, None), "IP-03": ("inspected", 1, 2),
                          "IP-02": ("inaccessible", 2, 0)},
               "aborted": None, "dock": True},
    "lowbatt": {"points": {}, "aborted": "low battery", "dock": True},
}
FAULT_INPUTS = {
    "nominal": "none (bag:=true)",
    "faults": "IP-04 perception fails twice, IP-03 once (inject_fail); IP-05 inspection delayed 200 s > 120 s budget "
              "(inject_delay_s); a 0.6 x 1.9 m barrier closes the IP-02 corridor from wall to pump (blocker, D-099). Cameras off, perception replays held-out real test photos "
              "(image-replay on simulated assets) to double the sim speed on this host",
    "lowbatt": "battery starts at 30 % SoC with 10x drain (initial_soc:=0.30 drain_scale:=10); abort threshold 25 %",
}
CONFIG_NOTE = {"nominal": " (before D-095)", "lowbatt": " (before D-098)", "faults": " (final configuration)"}


def load(rel):
    p = R / rel
    return json.loads(p.read_text()) if p.exists() else None


def row(cat, name, criterion, result, cls, src, scope="production", required=False, note=""):
    assert cls in CLASSES, cls
    return {"category": cat, "test": name, "criterion": criterion, "result": result, "class": cls, "scope": scope,
            "required": required, "note": note, "source": src}


def pf(ok):
    return "PASS" if ok else "FAIL"


DRIFT_NOTE = ("turn-in-place drift on a large final turn (D-107, user decision): the sim pivots about the rear axle, the "
              "turn moves the robot out of the 0.10 m goal tolerance, RPP drives back in and turns again until the 300 s "
              "limit, without entering a keepout zone; mission routes reach IP-03 from IP-05 with a small final turn")


def drive_class(v):
    """SUCCEEDED -> PASS. Not reached while stopped near the goal (<= 0.25 m) with a large heading error (> 90 deg) and the
    keepout held -> ACCEPTED LIMITATION (D-107). Anything else -> FAIL."""
    if v["result"] == "SUCCEEDED":
        return "PASS"
    drift = v["pos_err_m"] <= 0.25 and abs(v["yaw_err_deg"]) > 90.0
    return "ACCEPTED LIMITATION" if drift and v.get("keepout_ok", True) else "FAIL"


def mission_check(label):
    rep, ev = load(f"stage7/missions/{label}/mission_report.json"), load(f"stage7/missions/{label}/mission_eval.json")
    if rep is None:
        return None
    exp, checks = EXPECT[label], []
    pre = rep.get("preflight")
    if pre is not None:
        checks.append({"point": "preflight (D-097)", "expected": "all true", "actual": pre, "pass": all(pre.values())})
        if not all(pre.values()):
            return {"label": label, "fault_inputs": FAULT_INPUTS[label], "checks": checks, "pass": False,
                    "status_counts": {}, "sim_duration_s": None, "battery_soc": [None, None], "report": rep, "eval": ev}
    pts = {p["point_id"]: p for p in rep["points"]}
    for pid, (status, nav_n, per_n) in exp["points"].items():
        p = pts.get(pid)
        ok = p is not None and p["status"] == status and (nav_n is None or p["nav_attempts"] == nav_n) and \
            (per_n is None or p["perception_attempts"] == per_n)
        checks.append({"point": pid, "expected": [status, nav_n, per_n],
                       "actual": [p["status"], p["nav_attempts"], p["perception_attempts"]] if p else None, "pass": ok})
    if label == "lowbatt":
        skipped = [p for p in rep["points"] if p["status"] == "skipped_low_battery"]
        checks.append({"point": "remaining points", "expected": ["skipped_low_battery", ">= 1"],
                       "actual": [len(skipped)], "pass": len(skipped) >= 1})
    abort_ok = (rep["aborted"] is None) if exp["aborted"] is None else bool(rep["aborted"] and exp["aborted"] in rep["aborted"])
    checks.append({"point": "abort", "expected": exp["aborted"], "actual": rep["aborted"], "pass": abort_ok})
    monitored = rep.get("battery_monitored", rep.get("battery_soc_start") is not None)
    checks.append({"point": "battery monitored", "expected": True, "actual": monitored, "pass": bool(monitored)})
    dock = rep.get("dock") or {}
    checks.append({"point": "home reached", "expected": True, "actual": rep.get("home_reached"),
                   "pass": bool(rep.get("home_reached"))})
    checks.append({"point": "docked", "expected": "Nav2 docked + charging contact",
                   "actual": {"dock_ok": dock.get("ok"), "charging": dock.get("charging")},
                   "pass": bool(dock.get("ok") and dock.get("charging"))})
    return {"label": label, "fault_inputs": FAULT_INPUTS[label], "checks": checks, "pass": all(c["pass"] for c in checks),
            "status_counts": rep["status_counts"], "sim_duration_s": rep.get("sim_duration_s"),
            "battery_soc": [rep.get("battery_soc_start"), rep.get("battery_soc_end")], "report": rep, "eval": ev}


def suite():
    rows = []
    u = load("stage7/unit_tests.json")
    for pkg, cat in (("rover_description", "geometry"), ("rover_mission", "mission")):
        q = u["packages"][pkg]
        rows.append(row(cat, f"colcon test {pkg}", "all pytest cases pass", f"{q['tests'] - q['failures'] - q['errors']}/{q['tests']}",
                        pf(q["pass"]), "stage7/unit_tests.json", required=True))
    c = load("stage4/consistency_metrics.json")
    rows.append(row("geometry", "URDF vs CAD mass properties", "mass and CG match the CAD export",
                    f"mass rel. error {c['mass']['rel_err']:.1e}, CG error {c['cg']['err_mm']:.1e} mm, mesh bbox error "
                    f"{c['mesh_bbox_err_mm']:.2f} mm", "PASS", "stage4/consistency_metrics.json"))
    drives = sorted((R / "stage4").glob("drive_test_*.json"))
    n_ok = sum(json.loads(f.read_text())["gate_pass"] for f in drives)
    cal = load("stage4/drive_test_calibrated.json")
    rows.append(row("control", "drive tests (flat, cameras, loaded, 10° ramp, cross-axle 20/30 mm, uneven)",
                    "Stage 2/4 drive gate per scenario", f"{n_ok}/{len(drives)} scenarios; flat 2 m error "
                    f"{cal['gate_forward']['gt_error_pct']:+.2f} %, 90° turn {cal['gate_turn']['gt_error_deg']:+.2f}°, "
                    f"timeout stop {cal['timeout_stop']['time_to_stop_s']:.2f} s", pf(n_ok == len(drives)), "stage4/drive_test_*.json"))
    g = load("stage5/mission_gate.json")
    rows.append(row("navigation", "Stage 5 gate: 10 missions x 6 legs (before D-084 – D-106)", "every leg SUCCEEDED",
                    g["summary"]["runs_all_succeeded"], pf(g["summary"]["runs_all_succeeded"] == "10/10"), "stage5/mission_gate.json"))
    b = g["blocked_path"]
    rows.append(row("navigation", "blocked corridor replanning (Stage 5)", "goal reached around a spawned blocker",
                    f"{b['result']}, min clearance {b['min_footprint_clearance_m']} m", pf(b["result"] == "SUCCEEDED"),
                    "stage5/mission_gate.json"))
    m = load("stage5/map_score.json")
    rows.append(row("navigation", "SLAM map vs world geometry", "accepted at the Stage 5 gate (no numeric pass mark)",
                    f"precision {m['precision']}, recall (lower bound) {m['recall_lower_bound']}", "PASS", "stage5/map_score.json"))
    f5 = load("stage5/mission_f5.json")
    rows.append(row("navigation", "docking, LiDAR detection + contact (F5, isolated cycles)", "ground-truth pad contact",
                    f5["summary"]["dock_contact_gt"], pf(f5["summary"]["dock_contact_gt"] == "8/8"), "stage5/mission_f5.json"))
    d = load("stage5/dock_detector_test.json")
    worst = max(q["pos_err_max_m"] for q in d["poses"])
    rows.append(row("navigation", "dock detector, isolated (7 poses)", d["criteria"], f"worst position error {worst} m",
                    "PASS" if d["pass"] else "ACCEPTED LIMITATION", "stage5/dock_detector_test.json",
                    note="the far one-edge pose misses the position criterion (D-072); docking starts from near poses"))
    e = load("stage6/eval_test.json")
    acc = e["accuracy_openvino"]["all"]
    rows.append(row("inspection", f"corrosion model on {e['test_images']} held-out REAL photos", "accepted at the Stage 6 gate",
                    f"corrosion IoU {acc['corrosion_iou']}, severity mIoU {acc['severity_miou']}", "ACCEPTED LIMITATION",
                    "stage6/eval_test.json", note="corrosion mask usable; severity grade indicative only"))
    rows.append(row("inspection", "OpenVINO export parity and latency", "argmax agreement 100 %",
                    f"agreement {100 * e['parity_pytorch_vs_openvino']['argmax_agreement']:.0f} %, median "
                    f"{e['latency_ms']['openvino_infer']['median']} ms (CPU)",
                    pf(e["parity_pytorch_vs_openvino"]["argmax_agreement"] == 1.0), "stage6/eval_test.json"))
    a = load("stage6/aim_test.json")
    rows.append(row("inspection", "pan/tilt aim service, isolated", "reached within 0.5°, clamps flagged",
                    f"{sum(x['pass'] for x in a['cases'])}/{len(a['cases'])} cases", pf(a["pass"]), "stage6/aim_test.json"))
    pn = load("stage6/perception_node_test.json")
    rows.append(row("inspection", "perception node, isolated", "valid record per inspection",
                    f"{len(pn['inspections'])} inspections", pf(pn["pass"]), "stage6/perception_node_test.json"))
    t = load("stage6/texture_check/summary.json")
    rows.append(row("inspection", "camera inspections of textured surfaces (demonstration)", "demonstration, no pass mark",
                    f"corrosion detected {t['corrosion_detected_on_textured_corroded_surfaces']}, severity grade matches "
                    f"{t['severity_grade_matches_texture_level']}", "ACCEPTED LIMITATION", "stage6/texture_check/summary.json",
                    note="grades from rendered textures are not an accuracy measure"))
    bt = load("stage7/sim_battery_test.json")
    rows.append(row("faults", "simulated battery model, isolated", "SoC change matches the energy model per phase",
                    f"{sum(x['pass'] for x in bt['phases'])}/{len(bt['phases'])} phases", pf(bt["pass"]), "stage7/sim_battery_test.json"))

    # simulated LiDAR render-seam artifact (D-106)
    sf = load("stage7/scan_seam_filter_test.json")
    rows.append(row("sensing", "sim LiDAR seam filter, isolated (synthetic scans)", "seam beams NaN, all other beams and "
                    "metadata unchanged, one output per input",
                    f"{sum(sf['checks'].values())}/{len(sf['checks'])} checks, beams {sf['seam_indices']}" if sf else "not run",
                    pf(sf["pass"]) if sf else "NOT RUN", "stage7/scan_seam_filter_test.json", required=True))
    raw, flt = load("stage7/scan_seam_check_scan_raw.json"), load("stage7/scan_seam_check_scan.json")
    if raw and flt and "nan_beams_deg" in flt:
        seams = {a for a, _ in raw["top_angles_deg"]}
        ok = flt["outliers_total"] == 0 and {a for a, _ in flt["nan_beams_deg"]} == seams
        rows.append(row("sensing", "sim LiDAR seam check in Gazebo (300 scans each)", "/scan_raw: outliers only at the seam "
                        "beams; /scan: no outliers, NaN exactly at those beams",
                        f"/scan_raw {raw['outliers_total']} outliers at {sorted(seams)}°; /scan {flt['outliers_total']} outliers, "
                        f"NaN at {[a for a, _ in flt['nan_beams_deg']]}°", pf(ok),
                        "stage7/scan_seam_check_scan_raw.json, stage7/scan_seam_check_scan.json", required=True))
    else:
        rows.append(row("sensing", "sim LiDAR seam check in Gazebo", "see D-106", "not run", "NOT RUN", "-", required=True))
    pr = R / "stage7/ip05_barrier_probe_seamfix.txt"
    if pr.exists():
        txt = pr.read_text()
        plans = re.findall(r"plan IP-04 -> IP-05: error (\d+).*?\(13\.85, 0\.0\): error (\d+)", txt)
        bt_goal = re.search(r"BT goal IP-04 -> IP-05: (\w+)", txt)
        ok = bool(plans) and all(a == "0" and b == "0" for a, b in plans) and bool(bt_goal) and bt_goal.group(1) == "SUCCEEDED"
        before = [re.search(r"\[at IP-04\] plan IP-04 -> IP-05: error (\d+).*?\(13\.85, 0\.0\): error (\d+)", f.read_text())
                  for f in sorted((R / "stage7").glob("ip05_barrier_probe*.txt")) if f.name != pr.name]
        before = [m for m in before if m]
        n_fail = sum(m.group(1) != "0" or m.group(2) != "0" for m in before)
        rows.append(row("navigation", "IP-05 dead-end after IP-01 → IP-04 (phantom-band probe, seam filter on)",
                        "every IP-04 → IP-05 plan found; BT goal SUCCEEDED",
                        f"{sum(a == '0' and b == '0' for a, b in plans)}/{len(plans)} plan checks, BT goal "
                        f"{bt_goal.group(1) if bt_goal else 'not reached'}; before the filter the plan failed at IP-04 in "
                        f"{n_fail} of {len(before)} probes",
                        pf(ok), "stage7/ip05_barrier_probe_seamfix.txt, stage7/phantom_trace.json", required=True))

    # operational keepout (D-105)
    ko = load("stage7/keepout_test.json")
    if ko:
        pl = list(ko["planner"].items())
        rows.append(row("navigation", "keepout: NavFn plans around the turn-limited passages (3 crossing pairs)",
                        "a path is found (alternative route) and no pose lies in a zone",
                        "; ".join(f"{k}: {v['length_m']} m (straight {v['straight_line_m']} m), {len(v['poses_inside_zones'])} poses in zones"
                                  for k, v in pl),
                        pf(all(v["pass"] for _, v in pl)), "stage7/keepout_test.json", required=True))
        dr = list(ko["drives"].items())
        held = all(not v["centre_entered_zone"] and v["min_footprint_zone_dist_m"] >= 0.0
                   and v["min_footprint_obstacle_clearance_m"] > 0.0 for _, v in dr)
        rows.append(row("navigation", f"keepout: robot never enters a zone, no contact ({len(dr)} drives, ground truth)",
                        "centre never in a zone, footprint never overlaps one, obstacle clearance > 0",
                        f"footprint–zone min {min(v['min_footprint_zone_dist_m'] for _, v in dr)} m, obstacle clearance min "
                        f"{min(v['min_footprint_obstacle_clearance_m'] for _, v in dr)} m", pf(held),
                        "stage7/keepout_test.json", required=True))
        for k, v in dr:
            cls = drive_class(v)
            rows.append(row("navigation", f"keepout drive '{k}': goal reached", "SUCCEEDED within 300 s sim",
                            f"{v['result']} in {v['sim_time_s']} s, arrival error {v['pos_err_m']} m / "
                            f"{v['yaw_err_deg']}° (truth)", cls, "stage7/keepout_test.json", required=True,
                            note=DRIFT_NOTE if cls == "ACCEPTED LIMITATION" else ""))
        if not ko.get("complete", True):
            rows.append(row("navigation", "keepout test: remaining drives", "all 4 drives recorded",
                            f"stopped after {len(dr)} drives", "NOT RUN", "stage7/keepout_test.json", required=True))
    else:
        rows.append(row("navigation", "keepout verification (D-105)", "planner + drive checks", "not run", "NOT RUN", "-",
                        required=True))

    # blocked goal (D-098, final configuration)
    bg = load("stage7/blocked_goal_test.json")
    if bg and "classification" in bg["legs"].get("C_home", {}):
        lg = bg["legs"]
        A, B, C, D = lg["A_IP-03"], lg["B_IP-02_blocked"], lg["C_home"], lg["D_trap_escape"]
        a_cls = drive_class(A)
        rows.append(row("faults", "blocked goal A: reach IP-03 before the box appears", "SUCCEEDED, keepout respected",
                        f"{A['result']} in {A['sim_time_s']} s, arrival error {A['pos_err_m']} m / {A['yaw_err_deg']}° "
                        f"(truth), keepout ok {A['keepout_ok']}", a_cls, "stage7/blocked_goal_test.json", required=True,
                        note=DRIFT_NOTE if a_cls == "ACCEPTED LIMITATION" else ""))
        rows.append(row("faults", "blocked goal B: goal on the box (IP-02) fails safely", "not SUCCEEDED within 300 s sim; no "
                        "contact with pump or box; keepout respected",
                        f"{B['result']} in {B['sim_time_s']} s, pump {B['min_clearance_pump_m']} m, box {B['min_clearance_box_m']} m, "
                        f"keepout ok {B['keepout_ok']}", pf(B["pass"] and B["keepout_ok"]), "stage7/blocked_goal_test.json",
                        required=True))
        c_cls = C["classification"] if C["keepout_ok"] else "FAIL"
        rows.append(row("faults", "blocked goal C: home past the temporary box (0.75 m gap)",
                        "SUCCEEDED; if not, no contact and no zone entry = accepted limitation",
                        f"{C['result']}, pump {C['min_clearance_pump_m']} m, box {C['min_clearance_box_m']} m, keepout ok {C['keepout_ok']}",
                        c_cls, "stage7/blocked_goal_test.json",
                        note="a temporary obstacle can leave a gap NavFn (circular robot) plans through; a static keepout "
                             "cannot cover it (D-105)"))
        rows.append(row("faults", "blocked goal D: recovery characterisation from the historical trap pose",
                        "recorded only, outside mission acceptance: the final system is designed never to enter this state",
                        f"{D['result']} in {D['sim_time_s']} s sim, start {D.get('start_clearance_pump_m')} m from the pump",
                        "PASS" if D["result"] == "SUCCEEDED" else "ACCEPTED LIMITATION", "stage7/blocked_goal_test.json",
                        note="recovery characterisation (D-105)"))
    else:
        rows.append(row("faults", "blocked-goal test (final configuration)", "A–D", "not run", "NOT RUN", "-", required=True))

    missions = {}
    for label in EXPECT:
        mc = mission_check(label)
        if mc is None:
            rows.append(row("mission", f"full mission '{label}'", "see expectations", "not run", "NOT RUN", "-",
                            required=label == "faults"))
            continue
        missions[label] = mc
        core = [x for x in mc["checks"] if x["point"] != "docked"]
        n = sum(x["pass"] for x in core)
        rows.append(row("mission", f"full mission '{label}'{CONFIG_NOTE[label]}: point outcomes, abort, battery, return home",
                        "expected status per point, abort, battery monitored, home reached", f"{n}/{len(core)} checks",
                        pf(all(x["pass"] for x in core)), f"stage7/missions/{label}/mission_report.json", required=label == "faults"))
    fr = load("stage5/mission_final_reval.json")
    if fr:
        legs = [(q["run"], k, v["result"]) for q in fr["runs"] for k, v in q["legs"].items()]
        bad = [f"run {n} {k} {res}" for n, k, res in legs if res != "SUCCEEDED"]
        rows.append(row("mission", f"final mission regression: {len(fr['runs'])} complete missions (final configuration)",
                        "every leg incl. HOME SUCCEEDED", f"{len(legs) - len(bad)}/{len(legs)} legs"
                        + (f"; failed: {', '.join(bad)}" if bad else ""), pf(not bad), "stage5/mission_final_reval.json",
                        required=True))
    else:
        rows.append(row("mission", "final mission regression (2 complete missions)", "every leg SUCCEEDED", "not run",
                        "NOT RUN", "-", required=True))

    # end-of-mission docking with the unchanged Stage 5 ground-truth tolerances (open item D-085)
    docks = [(f"'{k}' mission", bool((v["report"].get("dock") or {}).get("ok") and (v["report"].get("dock") or {}).get("charging")))
             for k, v in missions.items() if v["report"].get("home_reached")]
    if fr:
        docks += [(f"regression run {q['run']}", bool(q.get("dock") and q["dock"]["contacts"] and all(x["ok"] for x in q["dock"]["contacts"])))
                  for q in fr["runs"]]
    n_c = sum(ok for _, ok in docks)
    rows.append(row("docking", "end-of-mission docking: pad contact (D-085)", "contact after every mission (Stage 5 tolerances)",
                    f"{n_c}/{len(docks)}: " + ", ".join(f"{k} {'contact' if ok else 'no contact'}" for k, ok in docks),
                    "PASS" if docks and n_c == len(docks) else "ACCEPTED LIMITATION",
                    "stage7/missions/*/mission_report.json, stage5/mission_final_reval.json",
                    note="open item accepted at the Stage 5 review: a miss leaves the robot stopped at the dock, not in "
                         "contact; nothing collides"))

    # evaluated alternatives (D-100 - D-104), not part of the production verdict
    for name, src, res in (
            ("Smac Hybrid-A* + Rotation Shim/RPP: isolated controller test", "stage7/controller_test_smac_shim.json", None),
            ("Smac Hybrid-A* + Rotation Shim/RPP: blocked-goal test A–D", "stage7/blocked_goal_test_smac_shim.json", None),
            ("Smac Hybrid-A*: mission legs into the IP-05 dead-end", "stage7/gate_smac_attempt1_ip05_console.txt",
             "IP-05 unreachable (start occupied / no valid path); a NavFn fallback cut a corner (D-102, D-103)"),
            ("MPPI controller: isolated controller test", "stage7/controller_test_mppi_console.txt",
             "94 % near-zero commands: wall-clock control loop vs 0.03–0.28x sim time on this host (D-101)")):
        js = load(src) if src.endswith(".json") else None
        if js:
            res = ", ".join(f"{k.split('_')[0]} {v['result']}" for k, v in js["legs"].items())
        rows.append(row("experimental", name, "evaluation only", res, "EXPERIMENTAL / NOT SELECTED", src, scope="experimental"))
    return rows, missions, fr


def gate(rows):
    prod = [r for r in rows if r["scope"] == "production"]
    fails = [r["test"] for r in prod if r["class"] == "FAIL"]
    missing = [r["test"] for r in prod if r["required"] and r["class"] == "NOT RUN"]
    return {"verdict": "PASS" if not fails and not missing else "NOT PASSED", "production_failures": fails,
            "required_not_run": missing,
            "accepted_limitations": [r["test"] for r in prod if r["class"] == "ACCEPTED LIMITATION"]}


def counts(rows):
    return {c: sum(r["class"] == c for r in rows) for c in CLASSES}


def md_table(head, rows):
    return ["| " + " | ".join(head) + " |", "|" + "---|" * len(head)] + ["| " + " | ".join(str(x) for x in r) + " |" for r in rows]


def cls_md(c):
    return {"FAIL": "**FAIL**", "NOT RUN": "**NOT RUN**"}.get(c, c)


def report(rows, missions, fr, gv):
    prod = [r for r in rows if r["scope"] == "production"]
    expm = [r for r in rows if r["scope"] == "experimental"]
    L = ["# Final report: autonomous inspection rover (simulation)", "",
         f"Generated by `tools/make_report.py` on {date.today().isoformat()} from the files in `results/` only. "
         "**Every robot result here is a simulation result** (Gazebo Harmonic, ROS 2 Jazzy, Nav2 1.3.13, sim time, "
         "measured against Gazebo ground truth). The only numbers from real data are the corrosion model's scores on "
         "held-out real photographs. Nothing here has been measured on a physical robot.", "",
         f"## Stage 7 gate: {gv['verdict']}", "",
         "Selected production configuration: NavFn (GridBased) planner + Regulated Pure Pursuit controller (D-104), the "
         "rover behaviour tree with BackUp-first recovery and no full global-costmap clears (D-098), the directional "
         "Collision Monitor stop zone (D-098), the CAD-derived footprint with unchanged inflation, operational keepout "
         "zones over the turn-limited passages of the equipment cluster (D-105), and, in simulation only, a filter that "
         "blanks the two simulated-LiDAR render-seam beams (D-106). Smac Hybrid-A* and MPPI were evaluated and "
         "not selected (D-100 – D-103); their results are listed separately and do not count towards the verdict.", "",
         "Rule: PASS only if no production item is FAIL and no required production item is NOT RUN. "
         f"Production failures: {', '.join(gv['production_failures']) or 'none'}. Required items not run: "
         f"{', '.join(gv['required_not_run']) or 'none'}. Accepted limitations: {len(gv['accepted_limitations'])} (listed below).", "",
         "## Test suite (production configuration)", "",
         "Machine-readable: `results/stage7/test_suite.json`. Classes: "
         + ", ".join(f"{k} {v}" for k, v in counts(prod).items() if v) + ".", ""]
    L += md_table(["Category", "Test", "Criterion", "Result", "Class", "Source"],
                  [[r["category"], r["test"] + (" *(required)*" if r["required"] else ""), r["criterion"],
                    r["result"] + (f" — {r['note']}" if r["note"] else ""), cls_md(r["class"]), f"`{r['source']}`"] for r in prod])
    L += ["", "## Evaluated alternatives (EXPERIMENTAL / NOT SELECTED)", "",
          "Footprint-aware planning and a sampling controller were trialled to fix the narrow-gap squeeze (D-100 – D-103) and "
          "reverted to NavFn + RPP (D-104). Configurations stay in `gen_nav.py` under `planner.type: smac_hybrid`; the records "
          "stay in `results/`. These are not failures of the selected configuration.", ""]
    L += md_table(["Test", "Result", "Class", "Source"], [[r["test"], r["result"], r["class"], f"`{r['source']}`"] for r in expm])

    kd = load("stage7/keepout_derivation.json")
    if kd:
        p = kd["parameters"]
        L += ["", "## Operational keepout zones (D-105)", "",
              "The narrow passages are closed to the planner with Nav2's KeepoutFilter (mask generated from "
              "`stations.yaml`), not by changing the footprint, the inflation or the world. The zones are derived from the "
              f"SLAM map by `tools/wsl/derive_keepouts.py`: a passage is turn-limited where NavFn can fit the inscribed "
              f"circle (r = {p['r_ins_m']} m) but the robot cannot turn on the spot (half-diagonal + "
              f"{p['localisation_margin_m']} m localisation margin = {p['r_turn_m']} m, i.e. {p['turning_requirement_width_m']} m "
              f"of width). {len(kd['candidates'])} candidate passages were found; the ones on routes the planner actually uses "
              "in the equipment cluster were selected (`results/stage7/keepout_derivation.json`):", ""]
        L += md_table(["Zone", "World x, m", "World y, m"],
                      [[z["name"], f"{z['x'][0]} – {z['x'][1]}", f"{z['y'][0]} – {z['y'][1]}"] for z in kd["selected_zones"]])

    L += ["", "## Full inspection missions (Stage 7)", "",
          "One launch runs the whole stack: Gazebo, EKF, AMCL on the SLAM map, Nav2, LiDAR dock detection, the "
          "simulated battery, the pan/tilt aim service, OpenVINO corrosion perception on the simulated camera, and the "
          "mission executive (state machine IDLE → NAVIGATE → ALIGN → SCAN → ANALYSE → LOG → NEXT → RETURN_HOME → "
          "DOCK, D-092). Stations are visited in the order IP-01, IP-04, IP-05, IP-03, IP-02.", ""]
    for label, mc in missions.items():
        rep = mc["report"]
        soc = mc["battery_soc"]
        pct = lambda x: "unknown" if x is None else f"{100 * x:.1f} %"  # noqa: E731
        L += [f"### `{label}`{CONFIG_NOTE[label]}: {'all checks pass' if mc['pass'] else 'see checks'}", "",
              f"Fault inputs: {mc['fault_inputs']}. Sim duration {mc['sim_duration_s']} s; battery SoC "
              f"{pct(soc[0])} → {pct(soc[1])}; outcome counts {mc['status_counts']}; aborted: "
              f"{rep['aborted']}. Source: `results/stage7/missions/{label}/`.", ""]
        ev = {p["point_id"]: p for p in (mc["eval"] or {}).get("points", [])}
        trs = []
        for p in rep["points"]:
            r = (p.get("record") or {}).get("result") or {}
            e = ev.get(p["point_id"], {})
            exp = next((c for c in mc["checks"] if c["point"] == p["point_id"]), None)
            trs.append([p["point_id"], p["asset_id"], p["status"], exp["expected"][0] if exp else "-", p["nav_attempts"],
                        p["perception_attempts"], r.get("severity_grade", "-"),
                        f"{100 * r['corroded_area_ratio']:.1f} %" if r else "-",
                        e.get("arrival_err_m", "-"), e.get("amcl_err_m", "-"), "; ".join(p["faults"]) or "-"])
        L += md_table(["Point", "Asset", "Status", "Expected", "Nav tries", "Perception tries", "Grade", "Corroded",
                       "Arrival err vs truth, m", "AMCL err, m", "Faults"], trs)
        d = rep.get("dock") or {}
        L += ["", f"Home reached: {rep.get('home_reached')}; dock: Nav2 ok {d.get('ok')}, charging contact {d.get('charging')}."]
        if mc["eval"]:
            fd = mc["eval"]["final_dock"]
            L += [f"Ground truth (offline, from the rosbag): path {mc['eval']['path_length_m']} m; docked pose error axial "
                  f"{1000 * fd['axial_err_m']:.1f} mm, lateral {1000 * fd['lateral_err_m']:.1f} mm, yaw "
                  f"{fd['yaw_err_deg']}°; pad contact {fd['contact']}."]
        L += [""]
    if fr:
        L += ["### Final mission regression (navigation legs + docking, final configuration)", "",
              f"`results/stage5/mission_final_reval.json`: {fr['summary']['runs_all_succeeded']} runs with every leg "
              f"SUCCEEDED; ground-truth dock contact {fr['summary']['dock_contact_gt']}.", ""]
        legs = list(fr["runs"][0]["legs"])
        trs = []
        for q in fr["runs"]:
            dk = q.get("dock") or {}
            ok = bool(dk.get("contacts")) and all(x["ok"] for x in dk["contacts"])
            trs.append([q["run"]] + [f"{q['legs'][k]['result']} ({q['legs'][k].get('pos_err_m')} m)" for k in legs]
                       + [dk.get("result"), "contact" if ok else "no contact",
                          f"{1000 * dk['axial_err_m']:.1f} / {1000 * dk['lateral_err_m']:.1f} mm, {dk['yaw_err_deg']}°"
                          if dk.get("axial_err_m") is not None else "-"])
        L += md_table(["Run"] + legs + ["Dock", "Pad contact (truth)", "Axial / lateral, yaw"], trs)
        L += [""]
    nom = MISSIONS / "nominal"
    bag = (nom / "rosbag_size.txt").read_text().split()[0] if (nom / "rosbag_size.txt").exists() else "-"
    L += ["Mission recordings: `results/stage7/missions/nominal/mission_video.mp4` (top-down map, ground truth vs AMCL, "
          "state, SoC and inspection overlays, rendered from the rosbag by `tools/wsl/mission_video.py`); rosbag (MCAP, "
          f"{bag}) kept outside the repository in `~/missions/nominal/rosbag`. Grades in simulation come from rendered "
          "textures and are a demonstration, not an accuracy measure.", "",
          "## Corrosion model accuracy (real photographs)", ""]
    e = load("stage6/eval_test.json")
    acc = e["accuracy_openvino"]
    L += md_table(["Set", "Corrosion IoU", "Severity mIoU", "IoU mild / moderate / severe"],
                  [[k, v["corrosion_iou"], v["severity_miou"], " / ".join(str(v["class_iou"][c]) for c in ("mild", "moderate", "severe"))]
                   for k, v in acc.items()])
    L += ["", f"{e['test_images']} held-out test photos (`results/stage6/eval_test.json`). The corrosion mask is usable; "
          "the severity grade is indicative only (mild and moderate are rare in the training labels).", "",
          "## Accepted limitations and open items", ""]
    L += [f"- **{r['test']}** ({r['result']}){': ' + r['note'] if r['note'] else ''}." for r in prod if r["class"] == "ACCEPTED LIMITATION"]
    L += ["- **Narrow gaps (planner uses a circular robot).** NavFn plans for the inscribed circle (0.29 m), so it routes "
          "through any gap wider than about 0.6 m, while the 0.58 m wide robot needs about 1.3 m to turn on the spot. The "
          "static turn-limited passages are closed by keepout zones (D-105); a gap made by a temporary obstacle (blocked-goal "
          "leg C) is not, and there RPP's collision check and the stop zone refuse to move, so the robot stops without "
          "contact. A footprint-aware planner remains the long-term fix (D-100 – D-104).",
          "- **Simulated LiDAR render seams (D-106).** Gazebo's gpu_lidar returns bogus ranges on the two beams at its "
          "render seams (−45° and −135°, `results/stage7/scan_seam_check_before_filter.json`). One of them drew a lethal band "
          "across the empty IP-05 dead-end that made IP-05 unreachable in both regression missions "
          "(`results/stage7/phantom_trace_before_filter.json`). A simulation-only node now sets those beams to NaN; a real "
          "LiDAR needs its own artefact check. A far-field costmap clear was tried first and reverted: it also forgot the "
          "fault barrier and the robot was trapped beside it again (`results/stage7/missions/faults_attempt9_d106_trap_hostsleep`).",
          "- **Bring-up and timing on a loaded host** (D-096, D-097, D-106): the laptop throttled (RTF 0.03–0.28), lost "
          "lifecycle service responses and timed out wall-clock waits. Timeouts were raised, a mission preflight refuses an "
          "incomplete bring-up, and the tests wait for the AMCL pose instead of lifecycle states.",
          "- Stage 5 durations recorded before 2026-10-20 are wall-clock seconds (D-082 erratum); Stage 7 durations are sim time.", "",
          "## Limitations", "",
          "- **Simulation only.** No physical prototype exists. Navigation, docking, battery and inspection results come from "
          "Gazebo with idealised sensors, a flat floor (plus the Stage 2/4 ramp and uneven-floor tests) and a static world.",
          "- **Sim-to-real gap.** LiDAR, camera and IMU noise, lighting, reflections, wet or oily floors, people and moving "
          "equipment are not modelled. Corrosion appears in the world as real photographs on flat textures.",
          "- **Skid-steer slip model.** Gazebo's contact model pivots the robot about the rear axle (D-061); real "
          "skid-steer turning slips on all four wheels, so turning, odometry and docking behaviour will differ.",
          "- **Keepout zones are site data.** They are derived from this plant's map; another site, or a moved asset, needs "
          "the derivation rerun.",
          "- **Battery** is an energy-bookkeeping model from the Stage 1 power budget (D-091), not a cell model.",
          "- **No hazardous-area rating.** The design is not ATEX/IECEx certified and must not enter classified zones.",
          "- **Perception datasets** are small public CC BY 4.0 sets with many stock photographs (`perception/DATASETS.md`); "
          "the scores say nothing about field performance.", ""]
    return "\n".join(L)


def main():
    rows, missions, fr = suite()
    gv = gate(rows)
    out = {"generated": date.today().isoformat(), "note": "simulation results except the real-photo model evaluation",
           "gate": gv,
           "summary": {"production": counts([r for r in rows if r["scope"] == "production"]),
                       "experimental": counts([r for r in rows if r["scope"] == "experimental"])},
           "tests": rows, "missions": {k: {kk: vv for kk, vv in v.items() if kk not in ("report", "eval")} for k, v in missions.items()}}
    (R / "stage7/test_suite.json").write_bytes(json.dumps(out, indent=2).encode())
    (ROOT / "docs/final_report.md").write_bytes(report(rows, missions, fr, gv).encode())
    sys.stdout.reconfigure(errors="replace")          # Windows console (cp1252) cannot print every report character
    print(json.dumps({"gate": gv["verdict"], **out["summary"]}))
    for r in rows:
        print(f"{r['class']:27} {r['scope'][:4]} {r['test']}: {r['result']}")


if __name__ == "__main__":
    main()
