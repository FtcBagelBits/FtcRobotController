# Calibrate PollenBot with short runs

Use the **pollen-hive-v88** controls below only after checking the build in INIT.
The operator moves the robot and labels what only a person can see. The laptop does
the math. Keep the turret disabled. Check mechanical travel before powered tests.

**For each trial** change one thing in INIT, press START, do the short action, then
STOP. Ask for a download. You can run a batch before downloading. Nobody needs to
copy the telemetry. Start with unsaved edits. Save only after a repeat gives the
same result. A saved change takes effect the next time a mode initializes.

## 1. Calibration Odometry

1. On tiles, mark the starting outline and which end faces forward. Leave space to
   turn. Hold still during INIT until Pinpoint says READY. Press START and wait a second.
2. Use just the right stick to turn slowly in place **twice counterclockwise**.
   A short buzz marks one turn and a longer one marks two. Line up with the original
   marks and heading, release the sticks and pause a second.
3. Tap **Cross** once to start a new trial. Wait a second. Repeat **twice clockwise**.
   Line up, pause a second, STOP. Keep both directions in the same run.
4. The download suggests a pair of offsets or explains what to repeat. Try the pair
   in INIT with D-pad up/down to select, left/right for 0.5 mm, or hold R1 for
   5 mm steps. Repeat both spins. **Circle** restores trial defaults. **Square**
   in INIT writes the displayed pair to `odometry.properties` for PollenBot, the
   autos and Pollen practice. The separate Pedro tuning example uses code defaults.

The laptop samples four half-turns in each direction. An incorrect center can draw
a circle and still finish exactly at zero. We check the arcs, pod counts, pauses and
return error. A moving pivot or slipping wheel can look like a bad offset. The
initial screens reject more than 0.5 in return error or 5 mm disagreement. These
limits need field checks. X is the forward pod's left offset and Y is the sideways
pod's forward offset, in mm.

**Spins cannot establish distance scale.** Only if scale or direction needs checking,
use the [straight and sideways checks](ODOMETRY_BASELINE_TEST.md) between known
floor marks. A helper can push the unpowered drivetrain during INIT. Measure the
actual separation once. There is no need to drive a precise distance.

## 2. Calibration Hive Camera (No Motors)

1. If the mount or field changed, check lens and tag center heights once. Use the
   primary mark, square to the hive, near cell physically UP. Confirm the IDs below.
   Center the camera on that cell with all four tags visible for a sideways fit.
2. Press START. Tap **Square once** and stay still for about six seconds. It fits the
   tilt, then checks UP on fresh frames. Wait for **UP passed** before tipping the cell.
3. Tip that same cell DOWN, let it settle, then tap **R1**. Wait about three seconds.
   A hidden tag can verify that shooting stayed blocked. **BLOCKED ONLY** leaves
   DOWN height unverified. A false UP rejects the check.
4. Verify the cell ID. **Cross** saves the checked candidate to `camera.properties`
   after both checks pass. **STOP** without Cross keeps the old profile. The report
   records both measurements and the decision. To check a saved profile from another
   mark, use a new run with **Circle** for UP and **R1** for DOWN. Fit only at Primary.

| Cell | Red IDs | Blue IDs |
| --- | --- | --- |
| Primary | 34–37 | 42–45 |
| Secondary | 30–33 | 38–41 |

In INIT, D-pad selects and edits, Triangle resets one row. **Square in INIT writes
manual settings directly**. Leave it alone during trials. For a calibrated mount,
try reducing “Auto UP extra height in” and “Auto ignored outliers” toward zero, one
at a time. The initial values of 3 inches and 2 frames come from the earlier robot.
Verify both starts, visible DOWN, tipping, lost tags and repeated UP before adopting
tighter values. A single steady UP check cannot prove a new match threshold.

## 3. Calibration Drainer Servo

Check the arm can travel freely. D-pad selects and edits up, down, shot clearance
(percent of the way down) and manual step size during INIT. Triangle restores defaults.
Press START, wait two seconds, tap **Cross** for down and again for up. Wait two
seconds after **each** command. **Circle** tests shot clearance with no launcher.
Return to up before STOP. D-pad up/down nudges the arm after START.

The download shows command, Hub readback and current. Current is shared across
servos. Only the operator can confirm that the arm actually moved and cleared the
mechanism. Report binding or interference. Once verified, enter the same values in
INIT and use **Square** to save up, down and clearance in `drainer.properties`.
Step size is local. The shared profile replaces old `collection.down` and flower
practice `down` overrides. Check the new presets before the first powered run.
PollenBot INIT can still adjust the endpoints for a single run.

## 4. Calibration Launcher

Once the team has checked the rebuilt hardware, use this stationary mode to
compare the intake, agitator and launcher. The wheels stay off. Check the arm
can reach the displayed clearance. In INIT try one adjustment at a time. These
edits stay separate from PollenBot. The intake agitator row replaces the unused
drive row. R2 now uses the same reduced inward agitator setting as PollenBot.

After START use R2 and L2 as in TeleOp. Hold R1 for the trial, **release R1**
to finish the measurement, then STOP. For repeated runs at the same settings
release R1 between volleys. No stopwatch or transcription is needed.

The download includes `traces/launcher-*.csv` and a section per run in
`calibration-summary.md`. Compare battery voltage, spin-up time, lowest speed
as a percentage of target and the time taken to recover. Dips are estimates.
Only the driver or an independent observation can confirm what actually scored.

## 5. Calibration Flower Drain

After checking the rebuilt intake and arm, line up using the placement shown
in INIT. Start empty and use a known load of at most four pollen. Use the same
mark and load each time. Keep the first run at the existing setting only if the
team has checked it on this hardware. This mode moves the wheels.

Use **Flower roller power** in INIT to compare two settings without a new build.
The range is 0.05 to 1.00 in steps of 0.05. The default remains 1.00. Leave
swing power and dwell alone for this comparison. After STOP, count what stayed
in the robot. Compare that observation with the recorded intake command and
phase in the download’s `pollen-hive/auto/auto-*.csv` file. Look for `flower-practice` on the START row. The roller cannot count pollen.

Practice and the two autos each save their own value. A practice change stays
in practice. Match plans use their setting through the last intake dwell as
they start back. This row leaves TeleOp, feed assist and park unchanged.
Old hidden intake settings are ignored. Check each match plan separately.

## After STOP, the agent handles the download

From the laptop checkout on the intended Hub network, run the normal commands.

```sh
bash tools/ftc.sh logs "$HOME/Desktop/hive-session-$(date +%Y%m%d-%H%M%S)"
python3 tools/run-history.py "$HOME/Desktop"
```

Read `calibration-summary.md` in the downloaded folder or ZIP. Match the build and
file time to the trial. For deeper inspection use `pollen-hive/traces/odometry-*.csv`,
`traces/drainer-*.csv` and `reports/camera-*.txt`. For match runs start with
`auto-summary.md`. Report the evidence, uncertainty and one next action. Missing or
truncated data calls for a recording check before another run.

Keep the raw folder and ZIP out of Git. Follow [run history](RUN_HISTORY.md) and
[storage rules](POLLEN_LOGGING.md). Analysis never edits the Hub or code. Most
iterations need only an INIT change. See [desktop tools](DESKTOP_TOOLS.md).
