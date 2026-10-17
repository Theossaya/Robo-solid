# Service-Access Proposals (Stage 3 closure, item 3)

*params v1.2.0 · 2026-10-17. Proposals A–C are **not modelled** (waiting for approval). Section D is modelled.
Constraints respected: no change to wheel positions, sensor frames, camera height, mast location, ground clearance or
external envelope.*

Baseline problem (audit): the electronics, the gearmotor lift-out and the LiDAR cable all need the **lid** off. The lid
carries the mast + pan/tilt head (~4 kg), the LiDAR and its guard, so every one of those jobs means disconnecting the mast
and LiDAR harnesses first.

## A. Electronics enclosure: top access panel vs right-side slide-out tray

| | **A1: Top access panel in the lid** | A2: Right-side slide-out tray |
|---|---|---|
| Concept | Bolted, gasketed 3 mm panel over a 200 × 240 mm lid opening between the mast flange and the LiDAR; doubler frame under the lid edge | Drawer on two slides through a 200 × 75 mm door in the right wall, between the wheels |
| Added parts | Panel, EPDM gasket, 20 mm doubler frame, 8× captive M5 + clinch nuts | Door + gasket, 2 drawer slides, door latch, cable drag chain/service loop |
| Mass change | **+0.35 kg** (panel 0.54 + frame 0.14 + gasket/screws 0.06 − cut-out 0.39) | **+0.55 kg** |
| CAD changes | Lid cut-out + doubler; new panel part. Nothing else moves | Wall cut-out, slides, door. Electronics box turned 90° (0.24 m doesn't fit the 0.22 m gap between the wheels). **Right ultrasonic sensor must move** (it sits in the door band). **IMU must move off the tray** (it would slide out with it) |
| Structural stiffness | Lid is the mast foundation: keep ≥ 25 mm ligament to the mast flange and ≥ 16 mm to the guard post, and restore bending stiffness with the doubler. Stage 8 FEA to confirm | Both side walls would then be cut near mid-span (battery hatch left, door right), which weakens the tub in torsion just where cross-axle loads peak (X-001) |
| Cable routing | Unaffected; nothing is mounted on the panel | Every electronics cable needs a moving service loop / drag chain for ≥ 200 mm travel |
| Removal clearance | Boards, fuses, connectors and the compute unit are reachable over ~2/3 of the box (x −40…+120 mm). Lifting the **whole** box out still needs the lid off (box 240 > opening 200 mm); that's rare | Whole box slides out, but only after the box is turned 90° |
| Mast / LiDAR interference | None (25 mm and 16 mm ligaments, panel flush below the scan plane) | None |
| Sealing / IP | One more gasketed joint on a horizontal face. IP54 achievable with compressed EPDM, a raised lip and a drip edge | Vertical door seals well against rain, but the slides and cable exit make IP54 harder |
| Maintenance benefit | 8 screws (~2 min) instead of the lid job (~20 min, two harnesses) | No lid job; full box access |
| New failure modes | Gasket compression set; screws over-torqued or lost (captive); cable chafe at the opening edge (edge trim) | Drag-chain cable fatigue, slide corrosion, door latch, sensor moves |
| Audit impact | New parts in the static-interference check; mass margin 6.5 → 6.2 kg; new checks: panel ligament ≥ 25 mm, access window covers ≥ 60 % of the electronics box | Ultrasonic and IMU **frame changes** (needs approval), envelope when extended, side-wall stiffness |

**Recommendation: A1, the top access panel.** It is simpler, moves no sensor or frame, keeps both side walls intact,
and fixes the most frequent jobs (connectors, fuses, compute unit). Full electronics-box replacement still needs the
lid off; that should be rare.

## B. Gearmotor removal without disturbing the wheel side

| | **B0: Keep the wheel-side sequence, add design aids** | B1: Rigid flange coupling at the motor output |
|---|---|---|
| Concept | Shaft is a slip fit with a retaining circlip; motor flange screws reachable from above; documented procedure: wheel → hub → withdraw shaft outward → unbolt motor → lift (lid off) | Shaft-end flange + motor output flange (4× M5, spigot): unbolt and slide the motor 5 mm inboard, then lift; wheel, hub, shaft and bearing untouched |
| Added parts | Circlip groove, spec note | 2 steel flanges + 4 screws per module |
| Mass change | **0 kg** | +0.12 kg × 4 = **+0.5 kg** |
| CAD changes | Shaft groove (cosmetic) | Shaft shortened with an end flange, motor output flange. **The flange pair needs ~8 mm of axial length, which cuts the 10 mm left/right motor tip gap to ~2 mm** unless the motor gets shorter |
| Maintenance benefit | No new parts; the procedure exists and works | Saves ~5–7 min per motor swap and doesn't disturb the bearing or seal |
| New failure modes | Bearing seal disturbed on reassembly (replace the seal) | Coupling bolts loosening (thread locker / Nord-Lock), misalignment and run-out, an extra joint in the drive path |
| Sealing / IP | Wheel-side seal is opened, so reseal it | None (internal) |
| Audit impact | None | Motor tip gap 10 → ~2 mm (would fail the 8 mm check); new interference pairs |

**Recommendation: B0.** The lift-out needs the lid off in **both** cases (the motors sit at x = ±0.21 m, outside the
proposed A1 opening), so a coupling saves only the wheel step. It also costs 0.5 kg and leaves no room in the 10 mm
motor tip gap. Removing the wheel stays simpler and more reliable.

## C. LiDAR bulkhead connector

| Item | Proposal |
|---|---|
| Concept | IP67 **M12 8-pin panel-mount bulkhead** in the lid at x ≈ 205 mm, y ≈ +50 mm (beside the LiDAR riser, clear of the guard post). The LiDAR keeps a short pigtail with a **right-angle** M12 plug. Inside, the harness runs to the electronics |
| Added parts | Bulkhead receptacle + O-ring + lock nut, right-angle pigtail plug, dust cap |
| Mass change | **+0.08 kg** |
| CAD changes | Replace the open Ø20 lid cable hole with an M16 bulkhead hole; receptacle envelope below the lid (clear of the electronics box, x > 120 mm); plug envelope above the lid |
| Maintenance benefit | Unplug, remove the guard-post screw and 3 riser screws, lift the LiDAR off. **Lid stays closed** |
| New failure modes | Coupling nut loosening under vibration (locking nut, torque mark); contact corrosion if left unmated (dust cap) |
| Sealing / IP | **Improves**: the current open cable hole becomes an IP67 sealed bulkhead |
| Audit impact | New check: mated right-angle plug top ≥ 10 mm below the scan plane (estimated 293 mm vs plane 315 mm, so 22 mm); static interference with the riser and guard post |

**Recommendation: C, as proposed.**

## D. Modelled now (approved)

| Part | Added parts | Mass | CAD change | Benefit | Failure modes / complexity | Sealing / IP | Audit impact |
|---|---|---:|---|---|---|---|---|
| Battery connector | SB50-class connector on the battery's hatch-side face | +0.05 kg | New part; moves with the battery | Disconnect through the hatch with the battery seated; removing the battery then disconnects nothing else | Connector wear (rated mating cycles); keep the plug strain-relieved | Inside the tub, so none | Battery path check treats it as part of the battery; reach check: inside the hatch window |
| Battery-hatch cover | 2 mm 5052 cover, 1 mm EPDM gasket, 6× captive M4 (2 top, 2 per side), 6 tapped holes in the left wall | +0.15 kg | New part; 6 holes in the tub wall | Battery access in 6 screws | Gasket compression set; tapped threads in 2.5 mm aluminium are weak, so **use rivet nuts / clinch nuts** in the real part | Gasketed; the bottom edge has only the 2.5 mm floor strip, so the bottom seal relies on side-screw compression. **Weak point for IP54**, flagged | Lies in the 20 mm wheel running gap (y 190–196 mm incl. screw heads); envelope and ground clearance unchanged |
| Camera-head rear cover | 3 mm cover, 4× M3 | within the 1.2 kg head envelope | New body on the head's rear face | Camera and lens service without removing the head | Seal needs an O-ring / gasket groove in the real part | Gasket assumed | Included in the pan/tilt sweep; swept plate clearance 14.5 → 14.2 mm |
