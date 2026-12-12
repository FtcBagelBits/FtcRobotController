# Pit tests • One mechanism at a time

**4 Calibration** &nbsp; Use a clear practice area. Start empty, mark the starting pose and assign someone to STOP. Check the build in a Pollen mode. Leave the turret zip-tied forward. Calibration Turret is disabled.

## Isolate a fault from the TeleOp list

| Choose | Run and check |
| --- | --- |
| **Calibration Drainer Servo** | START applies up. Tap Cross to toggle 0.45 / 0.02. D-pad up/down nudges by 0.01. Compare motion, the commanded position and hub pulse readback. Servo current covers all ports. If the pulse changes but the arm stays put, STOP and inspect port 0, plug, horn and linkage. |
| **Calibration Launcher** | With the path clear, hold R1 for spin-up and feed. Release. L1 reverses. Check measured speed against 1040 ticks/s and note the recovery after each ball. A feeding timer alone does not prove the launcher reached speed. |
| **Calibration Odometry** | Keep still for zeroing. Compare a measured forward move to X, left to Y and a measured turn to heading. Check for drift at rest before testing a route. |
| **Calibration Pedro Pathing** | Use the pose display to cross-check localization. Leave room for a powered test path. Do not start a path in the pit. |
| **Calibration Hive Aim** | Start in the primary wall pose. Begin with an empty robot. D-pad left selects camera, right selects odometry. Tap Circle and compare the final heading at the same spot. Record the source and error. |
| **Calibration Hive Camera (No Motors)** | Check tag IDs and heights on sheet 4. For intermittent detections use **Calibration Hive Pipeline Benchmark** on sheet 5. |

## Test a pickup from the Autonomous list

**Calibration Garden Pickup** — face the wall behind the balls. Start the front chassis edge 15.24 cm from that wall and the right edge 2.54 cm from the side wall. It strafes right, then drives in. Start with zero repeats for a single pass. Practice defaults to one repeat, or two passes total. Match defaults to one pass total.

**Calibration Flower Drain** — with power off, mark where the arm is centered and fully seated. Start **29 cm back** from that mark with the intake facing the opening. Check the displayed distance. Start with both cycle counts zero to check the approach and withdrawal. Practice defaults to three lateral cycles and two cleanup cycles. Full flower routes use two of each.

Both use Pinpoint. D-pad selects and edits. Triangle resets a row, Circle resets the profile, Square saves it. Use STOP after each run. Measure the final position before moving the robot.

**For shots and return drills** use sheet 4. Test **Calibration Primary Shot Only** or **Calibration Secondary Shot Only** before a full route. **Calibration Garden + Return** and **Calibration Angled Primary** exercise different paths from the Match autos.

**Record** &nbsp; Mode _______________ &nbsp; Change _______________ &nbsp; Result ___________________
