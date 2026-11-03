# Stage 7 gate: mission, faults, tests, report

**Gate type: HUMAN (final review).** Status: **APPROVED** 2026-11-03 by the user (Eric Favour), reviewed commit
`c229770`, with every accepted limitation below and in `docs/final_report.md` as documented. Generated verdict (`test_suite.json`):
**PASS**: no production FAIL, no required item NOT RUN, 9 accepted limitations (listed in the report). All numbers are simulation results recorded in
`results/` (Gazebo Harmonic, ROS 2 Jazzy, sim time), except the corrosion model's held-out real-photo evaluation.
The full report, generated from `results/` only, is `docs/final_report.md`; the test suite is
`results/stage7/test_suite.json` (both from `tools/make_report.py`).

## Plan items (docs/PROJECT_PLAN.md, Stage 7)

| Item | Delivered | Evidence |
|---|---|---|
| State machine IDLE → NAVIGATE → ALIGN → SCAN → ANALYSE → LOG → NEXT → RETURN_HOME/DOCK | `rover_mission`: `mission_core.py` (pure logic, 10 unit tests) + `mission_executive.py` (ROS adapter), `mission.launch.py` (D-092) | `results/stage7/unit_tests.json`, mission timelines |
| Fault: navigation fails twice → inaccessible, continue | `faults` mission: IP-02 blocked by a spawned box | `results/stage7/missions/faults/` |
| Fault: perception fails → retry once | `faults` mission: IP-03 fails once then succeeds; IP-04 fails twice → `perception_failed` | same |
| Fault: battery below threshold → abort and dock | simulated battery (D-091, isolated test 3/3 phases); `lowbatt` mission | `results/stage7/sim_battery_test.json`, `results/stage7/missions/lowbatt/` |
| Fault: inspection timeout | `faults` mission: IP-05 perception delayed 200 s against a 120 s budget | `results/stage7/missions/faults/` |
| Test suite (geometry, control, nav, inspection, faults) | `results/stage7/test_suite.json`: pass/fail against criteria fixed before the runs, plus metrics recorded without a pass mark (D-094) | `tools/make_report.py` |
| Rosbag of a full mission + video | `nominal` mission: MCAP rosbag (`~/missions/nominal/rosbag`, size in `rosbag_size.txt`, not committed) and `mission_video.mp4` rendered from it (`tools/wsl/mission_video.py`) | `results/stage7/missions/nominal/` |
| Report from `results/` only, with limitations | `docs/final_report.md` (simulation only; no ATEX/IECEx; sim-to-real gap; skid-steer slip model) | `tools/make_report.py` |

Ground-truth errors for the bagged mission come from an offline evaluation of the rosbag (`tools/wsl/mission_eval.py`,
D-093); the executive itself never reads ground truth.

## Run history

- `nominal` (bag): 5/5 inspected, home reached, docked with charging contact.
- `faults` attempt 1: every point reached its expected outcome, but the Windows host slept during RETURN_HOME and the
  run died without a report. Timeline kept in `results/stage7/missions/faults_attempt1_hostsleep_timeline.txt`. It
  also showed a duplicate NEXT event after an inspection timeout. That is fixed in `mission_core.py`, with a regression
  assertion in `test_inspection_timeout_moves_on`.
- `faults` attempt 2: points up to IP-02 as expected. It was killed by the runner's 3 h guard while Nav2 looped on
  the blocked goal (clear costmap → replan → re-detect; see D-095).
- `lowbatt` attempt 1: **invalid**. The battery node died on an integer `drain_scale` and the mission ran without the
  battery check (fixed, D-095).
- `lowbatt` attempts 2 and 3: the abort fired both times (SoC 0.226 / 0.227 < 0.25 after IP-05; IP-03 and IP-02
  skipped). Both runs then died before docking because the host went to sleep (application-requested sleep at 00:52;
  lid/accelerometer sleep at 11:26). Attempt 3 also ran on battery power, and velocity commands arrived ~0.9 s late and
  were dropped by the controller.
- `lowbatt` attempt 4: abort fired, but both return-home goals were aborted by the BT's 500 ms wall-clock goal
  acknowledgement wait on a throttled host (fixed, D-096). Record kept in `lowbatt_attempt4_bt_ack_timeout/`.
- `lowbatt` attempt 5 and `faults` attempts 3–4: bring-up left `joint_state_broadcaster` unconfigured or inactive
  (spawner wall-clock timeouts); stopped (fixed, plus a mission preflight, D-097).

### Final runs (records of this gate)

| Run | Points vs expectation | Abort | Home | Dock | Record |
|---|---|---|---|---|---|
| `nominal` (2026-10-22, bag) | 5/5 inspected | none | reached | **contact** (0.2 mm axial, 11 mm lateral, 2.1° vs truth) | `missions/nominal/` |
| `faults` (2026-11-03, final configuration: D-098, barrier D-099, keepouts D-105, seam filter D-106; cameras off, image-replay perception) | **5/5 statuses as expected**: IP-01 inspected; IP-04 perception_failed (2 tries); IP-05 inspection_timeout; IP-03 inspected on retry; IP-02 inaccessible (2 nav tries) | none | reached | **contact, charging** | `missions/faults/` |
| `lowbatt` (2026-10-24) | IP-01, IP-04, IP-05 inspected; IP-03, IP-02 skipped_low_battery | low battery (SoC 0.215 < 0.25) | reached | **failed** (collision check, approach timeout, detection lapse) | `missions/lowbatt/` |
| final regression, 2 missions (2026-11-03, final configuration) | 2/2 runs, every station SUCCEEDED (IP-03 4.8° / 4.1° off heading) | none | reached | run 1 0.030 m / −8.2°, **no contact**; run 2 0.021 m / −5.1°, **contact** | `results/stage5/mission_final_reval.json` |

Earlier `faults` runs with the D-098 BT are archived in `missions/`: `faults_navfn_pre_keepout` (2026-10-25) wedged in
the 0.9 m pump–vessel gap (led to D-105); `faults_d105` (2026-10-30, keepouts, before the seam filter) got home and
docked; `faults_attempt9_d106_trap_hostsleep` (D-106 far-field clear) trapped beside the barrier (clear reverted).

Isolated tests of the final configuration (2026-11-03):
- **Keepout** (`keepout_test.json`): NavFn plans around all 3 closed passages; in 4 drives the robot never entered a zone
  or touched anything (footprint–zone ≥ 0.129 m, obstacle ≥ 0.149 m). Drives 3 and 4 reached their goals; drives 1 and 2
  stopped 0.17 m / 155° and 0.03 m / −131° from the goal at the 300 s limit (turn-in-place drift, accepted limitation D-107).
- **Blocked goal** (`blocked_goal_test.json`, small 0.6 m box): **A** home → IP-03 0.08 m / −140° at 300 s (D-107);
  **B** blocked goal fails by itself in 35 s, pump 0.60 m, box 0.23 m; **C** home past the box fails without contact
  (box 0.105 m, accepted limitation D-105); **D** from the historical trap pose fails in 41 s without contact (recovery
  characterisation only).
- **LiDAR seam filter** (D-106): isolated 5/5; in Gazebo 0 seam outliers on `/scan` (467 on `/scan_raw`); IP-05 probe
  succeeds.
- `colcon test`: rover_description 31/31, rover_mission 10/10 (`unit_tests.json`).

The fault folder also holds an IP-05 record. That is the delayed perception call finishing after the executive had
already timed it out (expected; the mission report lists IP-05 as inspection_timeout).

**Navigation configuration of the gate (D-104 – D-106).** NavFn + RPP as in the Stage 5 gate, plus D-095 – D-099: executive navigation timeout 300 s sim, BT acknowledgement wait 5000 ms, spawner timeouts 180 s and the mission preflight, rover BT (no full global-costmap clears, BackUp first), direction-aware stop zone (50 mm ahead/behind, 20 mm at the sides, 50 mm when turning), fault barrier; keepout zones over the three turn-limited equipment-cluster passages (D-105); in simulation only, the LiDAR seam filter (D-106). CAD footprint, inflation and collision checking unchanged. `lowbatt` ran before D-098 (default BT and symmetric stop zone); the nominal run predates D-095 – D-099; no timeout or recovery was involved on the nominal path.

**Footprint-aware planner trial (D-100 – D-104, reverted).** Smac Hybrid-A* + Rotation Shim/RPP passed the isolated controller test 4/4 and the blocked-goal test 4/4 (`controller_test_smac_shim.json`, `blocked_goal_test_smac_shim.json`) but could not plan into the IP-05 dead-end, and its NavFn fallback cut a corner at rack R2 (`smac_fb_smoke_console.txt`); MPPI could not be validated on this host (wall-clock control loop vs sim time, `controller_test_mppi_console.txt`). The 10-run gate with Smac was not completed.

**Test conditions.** The host throttled to ~57–80 % CPU clock, RTF 0.03–0.28. The charger connection was intermittent
(AC lost and regained several times, including during the final regression, which was resumed after a clean stop) and
the host slept during some runs. Results are on sim time, but low RTF exposed
wall-clock timeouts (D-096, D-097).

## Findings and open items carried into the review

- **Blocked-goal trap (fixed, D-098).** The default BT forgot the box after each planning failure and drove into a 0.45 m pocket where the symmetric stop zone blocked every motion. Rover BT (no full global-costmap clears, BackUp first) and a direction-aware stop zone: leg B above, and leg D in the padded NavFn run.
- **Narrow gaps and turning room (static gaps closed, D-105; temporary gaps accepted).** NavFn plans for the inscribed circle (0.29 m), so it sends the robot into gaps it can enter but not pass or turn in. The static ones (the 1.04–1.08 m equipment-cluster passages, where the 2026-10-25 `faults` run wedged) are now keepout zones and the barrier fault mission gets home. A gap made by a temporary obstacle (0.75 m beside the small box, leg C) cannot be covered by a static zone: the robot stops there without contact. A footprint-aware planner remains the long-term fix (D-100 – D-104).
- **Simulated LiDAR render seams (fixed in simulation, D-106).** A real LiDAR needs its own artefact check.
- **Turn-in-place drift on a large final turn (accepted limitation, D-107).** Goals reached more than ~130° off heading can loop between turning and re-approaching until the 300 s limit (keepout drives 1–2, blocked-goal A); mission routes are not affected.
- **End-of-mission docking (D-085):** 3 of the 5 Stage 7 docks made contact (`nominal`, `faults`, regression run 2;
  `lowbatt` and regression run 1 stopped at the dock without contact).
- Severity grading is weak (real photos: severity mIoU 0.25; textured surfaces in simulation: 1/5 grades match).
- The dock detector's isolated test misses its far one-edge pose criterion (0.026 m vs 0.025 m, D-072).
- Wall-clock vs sim-time durations: Stage 5 records before 2026-10-20 are wall clock (D-082).

## Review checklist (for the reviewer)

1. Read `docs/final_report.md`. Each number should name its source file in `results/`.
2. Watch `results/stage7/missions/nominal/mission_video.mp4`.
3. Check the fault outcomes against the expectations in the report's mission tables.
4. Check that the limitations section covers what the project can and cannot claim.
5. Approve or request changes. Stage 8 (FEA) and Stage 9 (condition monitoring) remain.
