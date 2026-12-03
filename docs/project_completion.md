# Project completion assessment

*2026-11-19, after the Stage 8 approval. Based on `docs/PROJECT_PLAN.md` and the repository
evidence cited in each row. No completion percentage is given: the stages differ too much in size and risk for one
number to mean anything. A stage counts as complete only when its gate has a recorded pass (automated) or a recorded
human approval.*

## Two different things

- **The functioning autonomous rover (simulation).** The MVP (plan §5: Stages 0–7) passed its gates; Stage 7 was
  approved by the user on 2026-11-03 (`docs/stage7_gate.md`, commit `13f7937`). In Gazebo it patrols the mapped
  plant, runs five inspection points with corrosion detection, handles the plan's faults and docks, with 9 accepted
  limitations listed in `docs/final_report.md`. Nothing has been built or tested physically.
- **The full planned project.** Stage 8 (FEA and engineering verification, an extension) was approved on 2026-11-19
  with recorded open requirements (`docs/stage8_gate.md`). Still unfinished: Stage 9 (condition monitoring, marked
  optional), CI on GitHub Actions (§3, §4: Stage 4 "pytest + CI"), the final report update and the portfolio
  write-up (§1 deliverables).

One interaction to note: the Stage 8 revision adds a 0.73 kg doubler under the lid (D-114); rev2 (D-116) adds 1.6 g. The URDF used by the
simulation changes with it (`base_link` 19.143 → 19.875 kg, assembly CG x −18.2 → −21.9 mm,
`results/stage8/mass_change_rev1.json`). The Stage 7 results were recorded with the earlier mass. The 41 consistency
and unit tests pass with the new model (`results/stage8/unit_tests_rev1.json`). The regression on 2026-11-13 reran
the 8 drive tests (all pass) and one nominal mission (5/5, docked, same grades), recorded in
`results/stage8/regression/` (D-115).

## Stage status

| Stage | Status | Evidence |
|---|---|---|
| 0 Environment | **Complete** (automated gate passed 2026-10-17) | `docs/decisions.md` Stage 0 log; `results/stage0/` (18/18 ROS smoke tests, GPU check) |
| 1 Requirements, sizing, architecture | **Complete** (human gate approved 2026-10-17) | `docs/decisions.md` "Stage 1 gate"; `docs/requirements.md`; `calculations/results/stage1_report.md` |
| 2 Box-model robot in simulation | **Complete** (automated gate passed 2026-10-17) | `docs/decisions.md` Stage 2 log; `results/stage2/` |
| 3 CAD | **Complete** (human gate approved 2026-10-17) | `docs/stage3_gate.md`, `docs/stage3_closure.md` |
| 4 CAD into the robot model | **Complete** (automated gate passed 2026-10-17) | `docs/decisions.md` "Stage 4 gate"; `docs/stage4_review.md`; `results/stage4/` |
| 5 World, mapping, navigation | **Complete** (automated gate passed 2026-10-18; docking accuracy accepted as an open item, D-085) | `docs/stage5_gate.md`; `results/stage5/` |
| 6 Pan/tilt + perception | **Complete** (automated gate passed 2026-10-21) | `docs/stage6_gate.md`; `results/stage6/` |
| 7 Mission, faults, tests, report | **Complete** (human gate approved 2026-11-03) | `docs/stage7_gate.md`; `docs/final_report.md`; `results/stage7/test_suite.json` |
| 8 FEA and engineering verification | **Complete** (human gate approved 2026-11-19; PASS with recorded open requirements: F2 gearmotor rating, shaft steel, tyre stiffness ≤ 49 kN/m, steps ≤ 0.4 m/s, weld sizing/WPS, bonded-doubler qualification) | `docs/stage8_gate.md`; `results/stage8/` |
| 9 Condition monitoring | **Not started** (optional in the plan) | none |

## Remaining tasks

Effort is agent working time plus machine time, on this machine. "User" marks a decision or input only the user can
give. The scope column follows the plan: the MVP (Stages 0–7) is done, and Stage 8 was started as an extension. **Essential** means needed to close the scope that
was started (Stage 8) and to deliver what plan §1 lists as deliverables. **Optional** means the plan marks it
optional, or it goes beyond the plan.

### Stage 8 closure

| # | Task | Acceptance evidence | Depends on | Effort | Scope |
|---|---|---|---|---|---|
| 8.1 | Drive shaft and 6202 in LC2 | **Done (D-116, D-117):** steel spec ≥ 234 MPa; span 20.5 → 28 mm; shaft 1.61, s0 1.72. The tyre (≤ 49 kN/m) and step-speed (≤ 0.4 m/s) conditions are accepted as requirements, to verify at tyre selection | Tyre datasheet (before any build) | Done | Done |
| 8.2 | F2 gearmotor rating | **Closed as a requirement (your decision, D-116):** 2573 N radial at 10 mm inside the face, 353 N axial, 24 N·m, 198.8 N continuous for 2500 h. Verified only at gearmotor selection | Vendor data (before any build) | 0.5–2 days at build time | Essential before a build; closed for the simulation project |
| 8.3a | Lid A1 access-opening corners | **Done (D-116):** R10 corners; corner fillet converged at 20.2 MPa (FOS 9.7) | — | Done | Done |
| 8.3b | Qualify the bonded mast doubler (FEA assumes it fully composite, 12.7× local stiffness; bolted with slip 3.4×) | A bolted-contact FEA case or a stiffness test; the camera criterion already holds at either bound | none | 0.5–1 day (contact model, long runs) | Optional for the simulation project |
| 8.3 | Weld sizing and procedures: the mast fillet weld has a nominal check only; the tub seam welds are not sized; no WPS | Throat sizes per seam on a drawing or in the YAML, checked against the design code chosen for manufacture; or kept as a documented open manufacturing requirement | User choice of design code | 0.5–1 day for the calculations | Essential to record; solving it is a manufacturing task |
| 8.4 | Stage 8 human review and approval, then commit (CLAUDE.md rule 8) | **Done:** approved 2026-11-19, recorded in `docs/stage8_gate.md` and `docs/decisions.md`; committed | — | Done | Done |
| 8.5 | Integration regression after the CAD mass change (doubler +0.73 kg) | **Done 2026-11-13 (D-115):** drive tests 8/8 pass, nominal mission 5/5 inspected and docked (`results/stage8/regression/summary.md`). It needs repeating only if 8.1 changes the drive geometry or mass; repeating the fault and low-battery missions is optional | 8.1 (if the drive geometry changes) | Done (about 3.5 h machine time) | Essential, done |

### Stage 9 (optional in the plan)

| # | Task | Acceptance evidence | Depends on | Effort | Scope |
|---|---|---|---|---|---|
| 9.1 | Model input: the user's existing vibration model, or approval to train one on a named dataset with its licence (plan §8 item 8) | Model file and preprocessing on disk (not committed), licence recorded | User | User time only | Optional |
| 9.2 | Pump inspection point: simulated vibration sample → model → health status in the existing record format, with its node tested on its own (rule 4) | Isolated node test; the record schema extended; a mission run with the pump point recorded in `results/stage9/` | 9.1 | 2–4 days | Optional |

### Final integration and project infrastructure

| # | Task | Acceptance evidence | Depends on | Effort | Scope |
|---|---|---|---|---|---|
| I.1 | CI: GitHub Actions in a `ros:jazzy` container (colcon build, unit tests, URDF check, parameter-consistency test), as the plan's toolchain lists | A green Actions run on the pushed repository | User approval to create the GitHub repository and push (plan §8 item 3); there is no remote yet | 0.5–1 day | Essential per the plan's toolchain; optional if the user drops CI from scope |
| I.2 | Final report covers Stage 8 (and Stage 9 if done); generated from `results/` only | `docs/final_report.md` regenerated with an engineering-verification section and its limitations | 8.4 (and 8.5) | 0.5 day | Essential |
| I.3 | Final clean-checkout check: fresh clone, build, all tests pass | Console record in `results/` | I.1 or a local clone | 1–2 h | Essential |

### Portfolio deliverables (plan §1)

| # | Task | Acceptance evidence | Depends on | Effort | Scope |
|---|---|---|---|---|---|
| P.1 | Portfolio write-up in `portfolio/` (currently empty): problem, architecture, CAD, sizing, simulation results, perception metrics, FEA, limitations; every number cites `results/` | `portfolio/README.md` (or PDF) reviewed by the user | 8.4, I.2 | 1–2 days | Essential (a listed deliverable) |
| P.2 | Media: CAD renders (from `cad/exports/screenshots/`), the nominal mission video (`results/stage7/missions/nominal/mission_video.mp4`), FEA plots | Files in `portfolio/` | P.1 | 0.5 day | Essential with P.1 |
| P.3 | Decide where the Stage 7 rosbag lives (it is not committed; Git LFS, a release asset or local only) | Decision logged | User | User time | Optional |

### Optional future work (beyond the plan's acceptance)

- **Thermal inspection.** The thermal camera publishes in the simulation (Stage 0), but perception does not use it.
- **Docking accuracy.** End-of-mission contact was 3/5 (D-085, accepted). Turn-in-place drift on large final turns is accepted too (D-107).
- **Fuller FEA.** Possible additions:
  - a licensed frequency study, replacing the stiffness-based estimate;
  - fatigue, bolt and buckling checks;
  - a model with bolted contact, replacing the bonded joints;
  - a shell model of the thin walls;
  - drop and impact dynamics.
- **Physical testing.** Any physical prototype or test, which is the only way to support physical performance claims.
