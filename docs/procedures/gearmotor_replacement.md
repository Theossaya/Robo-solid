# Procedure: gearmotor replacement (B0, approved 2026-10-17)

*Applies to all four drive modules. Simulated design; the steps follow the CAD (params v1.3.0) and have not been
performed on hardware.*

**Why this sequence:** the gearmotor can't be withdrawn axially. Its inner end is 10 mm from the opposite motor, and
the shaft engages 20 mm into the gearhead. So the shaft comes out of the wheel side first, and then the motor lifts out
vertically. A flange coupling was considered (B1) and rejected: +0.5 kg, it would shrink the motor tip gap to ~2 mm,
and the lid would still have to come off.

**Tools:** hex keys 3/4/5 mm, circlip pliers, torque wrench, thread locker (medium), a new wheel-side shaft seal.

| # | Step | Note |
|---|---|---|
| 1 | Power off, E-stop pressed; open the battery hatch (6× M4) and unplug the battery connector | Battery stays seated |
| 2 | Chock the robot; lift the affected corner ≥ 15 mm | |
| 3 | Remove the wheel (hub screws) and slide the hub off | Wheel/hub are a slip fit on the shaft |
| 4 | Remove the shaft circlip (groove just outboard of the hub) and withdraw the shaft outward through the bearing | The bearing stays in its housing; replace the shaft seal on reassembly |
| 5 | Remove the lid: unplug the LiDAR at the M12 bulkhead and the mast harness at the gland; 10× M5 | The access panel (A1) does **not** reach the motors (x = ±0.21 m) |
| 6 | Unplug the motor connector; undo the motor-to-housing flange screws (4×, reachable from above with a ball-end hex key) and the tail-bracket screw | |
| 7 | Lift the gearmotor vertically out of the tub | Lift path is clear: battery and electronics tray are inside x = ±0.14 m |
| 8 | Reassemble in reverse: flange screws with thread locker, torque per motor datasheet; shaft circlip; new seal; wheel | |
| 9 | Re-run the wheel-direction check and the odometry calibration (Stage 2 drive test) | The separation multiplier is sim-calibrated; recalibrate on the real floor |
