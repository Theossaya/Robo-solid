# Stage 3 CAD audit (reported, not fixed)

| Item | Value |
|---|---|
| params_version | 1.3.0 |
| git_commit | b0c8e58897aef0715846ba6653ba3db55f4e20a6 |
| git_dirty | True |
| audit_script_sha256_12 | 6b6abf7c2669 |
| audit_script_last_commit | b6b16c2 |
| solidworks_version | 34.0.0 |
| timestamp | 2026-11-13T23:29:43+01:00 |

## Checks

| Check | Measured | Requirement | Margin | Unit | Result | Note |
|---|---|---|---|---|---|---|
| envelope length | 720.0 | <= 800.0 | 80.0 | mm | PASS |  |
| envelope width | 540.0 | <= 600.0 | 60.0 | mm | PASS |  |
| envelope height | 1045.0 | info (no requirement) | - | mm | PASS |  |
| ground clearance (lowest non-wheel part) | 65.0 | >= 60.0 | 5.0 | mm | PASS | chassis_tub-1 |
| gearmotor to chassis-floor gap | 4.5 | >= 3.0 | 1.5 | mm | PASS |  |
| wheel centre position deviation | 0.0 | <= 0.1 | 0.1 | mm | PASS |  |
| wheel contact (max |bottom z|) | 0.0 | <= 0.05 | 0.05 | mm | PASS |  |
| static interference (count) | 0 | 0 | 0 |  | PASS |  |
| left/right gearmotor tip gap | 10.0 | >= 8.0 | 2.0 | mm | PASS |  |
| mass (CAD empty + 11 kg spare payload) | 40.57 | <= 45.70 (budget) | 5.13 | kg | PASS |  |
| CG lateral offset |y| | 0.1 | <= 10 | 9.9 | mm | PASS |  |
| CG longitudinal offset |x| (empty) | 21.9 | <= 30 | 8.1 | mm | PASS |  |
| CG height (empty) | 239.5 | info (Stage 1 est. 236 with payload) | - | mm | PASS |  |
| LiDAR occluded sector (union) | 8.0 | <= 15.0 | 7.0 | deg | PASS | scan-plane intruders: mast_tube-1 @ 180deg (8.0deg); lidar_guard-1 @ 180deg (7.6deg) |
| battery slide-out: hatch side margin | 10.0 | >= 0 | 10.0 | mm | PASS |  |
| battery slide-out: hatch top margin | 20.0 | >= 0 | 20.0 | mm | PASS |  |
| battery slide-out: parts in path | 0 | 0 | 0 |  | PASS |  |
| pan/tilt sweep collisions incl. harness (CAD, 18 poses) | 0 | 0 | 0 | poses | PASS |  |
| pan/tilt min swept clearance (analytic, 0.5deg steps) | 14.0 | >= 12.0 (target) | 2.0 | mm | PASS | tolerance stack worst-case 1.5 mm, RSS 0.69 mm |
| harness (route R2) min clearance to moving head | 22.22 | >= 5 (no pinch) | 17.2 | mm | PASS |  |
| A1 lid ligament: opening to mast flange | 25.0 | >= 25.0 | 0.0 | mm | PASS |  |
| A1 lid ligament: opening to guard post | 16.0 | >= 12.0 | 4.0 | mm | PASS |  |
| A1 panel edge to guard post | 4.0 | >= 3.0 | 1.0 | mm | PASS |  |
| A1 access window coverage of electronics box (plan) | 66.7 | >= 60 | 6.7 | % | PASS |  |
| C bulkhead plug top below LiDAR scan plane | 18.0 | >= 10.0 | 8.0 | mm | PASS |  |
| F4 doubler to A1 doubler frame (x gap) | 5.0 | >= 3.0 | 2.0 | mm | PASS |  |
| F4 doubler to tub side wall | 22.5 | >= 5.0 | 17.5 | mm | PASS |  |
| F4 doubler to tub rear wall | 22.5 | >= 5.0 | 17.5 | mm | PASS |  |
| F4 doubler to lid edge bolt holes | 10.2 | >= 3.0 | 7.2 | mm | PASS |  |
| F4 doubler hole to harness gland (radial) | 3.0 | >= 2.0 | 1.0 | mm | PASS |  |
| F4 doubler to electronics box (vertical) | 26.0 | >= 10.0 | 16.0 | mm | PASS |  |
| F3 hatch corner radius: battery clearance at the corners | 10.0 | >= 5.0 | 5.0 | mm | PASS |  |
| F3 bore chamfer clears the housing boss fillet | 0.2 | >= 0.0 | 0.2 | mm | PASS |  |
| D-116 housing bore outboard of the 6202 (retaining-ring land) | 2.5 | >= 2.0 | 0.5 | mm | PASS |  |
| D-116 6202 inside the housing: inboard face to boss end | 12.5 | >= 0.0 | 12.5 | mm | PASS |  |
| D-116 A1 opening corner radius within the panel overlap | 10.0 | <= 12.0 | 2.0 | mm | PASS |  |

## Service access (report only, nothing changed)

| Item | Status | Finding |
|---|---|---|
| battery | OK | slides out through the left hatch; parts in path: none; hatch cover not yet modelled |
| battery connector | OK | on the battery's hatch-side face, inside the hatch window (170.0 x 105.0 mm); 55.0 mm plug clearance to the wall opening |
| battery hatch cover | OK | 2 mm cover + 1 mm EPDM gasket, 6x captive M4 (2 top, 2 per side); bottom edge has only the 2.5 mm floor strip, so sealing there relies on gasket compression from the side screws |
| electronics enclosure | OK (A1) | 8x captive M5 access panel between the mast flange and the LiDAR; boards, fuses, connectors and the compute unit reachable with the lid closed; whole-box replacement still needs the lid off |
| gearmotors (x4) | ACCEPTED (B0) | axial withdrawal not possible (tip gap 10.0 mm < 20.0 mm engagement) by design; procedure docs/procedures/gearmotor_replacement.md: wheel -> circlip -> shaft out -> unbolt -> lift (lid off) |
| pan/tilt actuators | OK | external at the mast top; head and yoke come off from above without opening the chassis |
| LiDAR | OK (C) | unplug the right-angle M12 at the lid bulkhead, remove the guard-post screw and 3 riser screws, lift off; lid stays closed; the open cable hole is replaced by an IP67 bulkhead |
| camera mounts | OK | 3 mm rear service cover on the head, 4x M3; included in the pan/tilt sweep |
