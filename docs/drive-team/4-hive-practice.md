# Hive match setup and practice

**Build pollen-hive-v75.** Print front/back. Full steps: `docs/POLLEN_HIVE_TESTING.md`.
Turret (camera on top) and intake face the hive; **back flat on the end wall**.

<img src="img/hive-height.svg" style="width:4.3in">

For intermittent tags, run **Calibration Hive Pipeline Benchmark** first (separate benchmark card).

## Camera setup and calibration (NO MOTORS)

Limelight named **limelight**; USB to Hub blue port. Saved AprilTag pipeline (code default 4): 36h11, **82.55 mm**, full 3-D.
Use **Calibration Hive Camera (No Motors)**, in the **TeleOp list**. It maps no motors or odometry and runs until STOP.

| Step | Do this |
| --- | --- |
| 1. Measure in INIT | Floor to lens center (default **15.5 in**); floor to UP/DOWN tag-row centers (**50.7 / 35.6 in** code defaults). D-pad selects/edits camera rows. Triangle resets one row; Square saves. |
| 2. Fit tilt | PRIMARY start (1 in from the center seam: launcher on the hive center), square to wall. Near cell **physically UP**. START. Check correct IDs; see all four for sideways fit. Square, hands off for **3 s**. Display uses CANDIDATE. |
| 3. Check UP | Still UP: D-pad **left**, then Circle. Hold still 3 s. Expect **PASS**. |
| 4. Check DOWN | Tip same cell DOWN, let it settle. D-pad **right**, Circle. Expect PASS, or **BLOCKED ONLY** if tags hidden. Hidden is not a DOWN height measurement. |
| 5. Save/reload | Cross saves after both checks. STOP / INIT / START verifies reload. Save before moving. Triangle forgets the cell/checks after changing starts. |

**Cell IDs:** primary red 34-37, blue 42-45; secondary red 30-33, blue 38-41. Confirm on the real hive.
Square starts a fresh candidate and clears checks. A rejected fit cannot save an old candidate.
Wrong label / noisy readings / inconsistent tags = reject. Correct measurements in INIT and repeat;
**no automatic DOWN-height adjustment**. Cross saves exactly the previewed numbers.

## Validate at each shooting start

- With the near cell UP, identify it, then check UP and DOWN. At secondary starts, validate the
  same mount; do not refit sideways from the offset position.
- Leave the display running: tip **20 times**, cover our tags while the other hive is visible,
  unplug/replug, rock through the middle. **Zero false UPs**. UNKNOWN means no shot permission.
- Test small placement errors, then restore S. A rigid mount, level chassis and negligible camera
  roll are assumed. Recalibrate if mount/height/pipeline geometry changes.

**Record:** lens _____ in; UP / DOWN tags _____ / _____ in; tilt _____ deg; cell IDs _____;
false UP _____ / 20. Capture reports save automatically. The screen tests the **camera gate only**.

<div class="page-break"></div>

## Practice one behavior at a time

| Driver Hub mode | Default / what happens |
| --- | --- |
| Calibration Primary Shot Only | **LIVE**. No drive. Fires within the first-shot window without checking UP. |
| Calibration Secondary Shot Only | **LIVE**. No drive. Waits for UP, fires, stops. |
| Calibration Garden + Return | **LIVE**. No launcher/agitator; collection intake on. Returns to S and stops, no park. |
| Calibration Garden Pickup | Start at the garden entry, already facing the pickup wall. No full match turnaround. |
| Calibration Flower Drain | Start lined up with the flower. Test drainer, contact, swings and withdrawal. |
| Calibration Angled Primary | Odo test. Two legs, turn, fire, turn back and park. No pickup. |
| Match and Beta | Use sheets 8, 9, 11 and 12. Both straight collection fallbacks are in Emergency (6 and 7). |

**Use the correct start.** Garden + Return is a legacy path without the two turnarounds. For match pickup tests run the intended route with the lane empty first. Isolated pickup modes have their own setup. See sheet 13.

## Before a full route

1. Check the physical zip tie and keep still during Pinpoint zeroing. Use a fresh battery. Keep a student ready to press STOP.
2. Set alliance in hive match INIT. D-pad left RED, right BLUE. Check the tag range. The camera profile is shared. D-pad up/down selects, left/right edits. LB/RB jumps five rows. Triangle resets one row, Circle restores route defaults, Square saves.
3. Check the build, LIVE, READY, changed rows and park plan. **All hive motor runs are live.** There is no dry-run selector.
4. Watch for a settled shot. Primary skips the camera on the first volley and needs UP on return. Secondary requires UP before its first volley and skips the return check. A gated shot requires more than 1 s of confirmed UP after settling.

<div class="side" markdown="1">
<img src="../POLLEN_HIVE_GARDEN.svg">

<div markdown="1">

## Calibration Garden + Return

The diagram shows the older route from S. It tests the drive and return, without shooting or parking. Measure return error and drift. A shift over 2 in or 10° before departure stops this practice run.

After STOP, download reports with `bash tools/ftc.sh logs NEW_FOLDER`. Record pickup count, turn clearance, time to stop, jams and false UPs. Use the baseline form for the full routes.

</div>
</div>
