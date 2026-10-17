# Stage 3 CAD audit (reported, not fixed)

| Item | Value |
|---|---|
| params_version | 1.2.0 |
| git_commit | e63761dbe956648ca19d85b842d137d0757ab39f |
| git_dirty | False |
| audit_script_sha256_12 | e98ebcb77acd |
| audit_script_last_commit | e63761d |
| solidworks_version | 34.0.0 |
| timestamp | 2026-10-17T17:38:29+01:00 |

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
| mass (CAD empty + 11 kg spare payload) | 39.45 | <= 45.70 (budget) | 6.24 | kg | PASS |  |
| CG lateral offset |y| | 0.0 | <= 10 | 10.0 | mm | PASS |  |
| CG longitudinal offset |x| (empty) | 19.5 | <= 30 | 10.5 | mm | PASS |  |
| CG height (empty) | 238.5 | info (Stage 1 est. 236 with payload) | - | mm | PASS |  |
| LiDAR occluded sector (union) | 8.0 | <= 15.0 | 7.0 | deg | PASS | scan-plane intruders: mast_tube-1 @ 180deg (8.0deg); lidar_guard-1 @ 180deg (7.6deg) |
| battery slide-out: hatch side margin | 10.0 | >= 0 | 10.0 | mm | PASS |  |
| battery slide-out: hatch top margin | 20.0 | >= 0 | 20.0 | mm | PASS |  |
| battery slide-out: parts in path | 0 | 0 | 0 |  | PASS |  |
| pan/tilt sweep collisions incl. harness (CAD, 18 poses) | 0 | 0 | 0 | poses | PASS |  |
| pan/tilt min swept clearance (analytic, 0.5deg steps) | 14.0 | >= 12.0 (target) | 2.0 | mm | PASS | tolerance stack worst-case 1.5 mm, RSS 0.69 mm |
| harness (route R2) min clearance to moving head | 22.22 | >= 5 (no pinch) | 17.2 | mm | PASS |  |

## Service access (report only, nothing changed)

| Item | Status | Finding |
|---|---|---|
| battery | OK | slides out through the left hatch; parts in path: none; hatch cover not yet modelled |
| battery connector | OK | on the battery's hatch-side face, inside the hatch window (170.0 x 105.0 mm); 55.0 mm plug clearance to the wall opening |
| battery hatch cover | OK | 2 mm cover + 1 mm EPDM gasket, 6x captive M4 (2 top, 2 per side); bottom edge has only the 2.5 mm floor strip, so sealing there relies on gasket compression from the side screws |
| electronics enclosure | ISSUE | only reachable by removing the lid; the lid carries ['lidar-1', 'lidar_guard-1', 'mast_tube-1'] (mast + pan/tilt head, LiDAR, guard), so opening it means disconnecting the mast and LiDAR harnesses |
| gearmotors (x4) | ISSUE | axial withdrawal blocked: L/R tip gap 10.0 mm < 20.0 mm shaft engagement. Removal sequence that works: wheel -> hub -> withdraw shaft outward -> unbolt motor flange -> lift vertically (requires lid off) |
| pan/tilt actuators | OK | external at the mast top; head and yoke come off from above without opening the chassis |
| LiDAR | ISSUE | bolts to the lid top (removable, guard post first), but its cable passes through a lid hole, so disconnecting it needs the lid off; a lid-mounted bulkhead connector would fix this |
| camera mounts | OK | 3 mm rear service cover on the head, 4x M3; included in the pan/tilt sweep |
