# Hive calibration and practice

**For the student rebuild use [short calibration runs](REBUILD_CALIBRATION.md).**
The live matches are Primary Flower Auto and Secondary Shooter - Angled. The
camera now checks UP automatically after the fit, then R1 checks DOWN.
The instructions below record earlier builds, including retired routes and controls.

For the v8 motion investigation and exact retest order, see [Hive auto diagnostics](POLLEN_HIVE_DIAGNOSTICS.md).

Intermittent tags? Start with the [automatic pipeline benchmark](POLLEN_HIVE_BENCHMARK.md).
It records raw detections before calibration passes; the current confirmation rule is unchanged.

Build **pollen-hive-v75**. Start fresh with the [rebuild sheet](drive-team/baseline.md). Read [match strategy](POLLEN_MATCH_STRATEGY.md) before testing pickup.

Use **Primary Shooter - Angled Left** when we shoot first and **Secondary Shooter - Angled** when our partner opens. Both start back to the end wall. The zip-tied turret, camera and intake face the hive. Set the primary edge 1 in from the center seam. Center the secondary between flower and seam.

**LIVE only.** Check the actual robot and keep someone on STOP. Use [beta pickups](drive-team/11-beta-pickups.md) and [beta roles](drive-team/12-beta-roles.md) for all five alternatives. Angled shots use odometry. Only the primary return and secondary opening volley need the UP check. A missed tip can leave four aboard.

Print [the two-page practice sheet](drive-team/print/4-hive-practice.pdf). This guide explains the
controls and checks in full; [desktop tools](DESKTOP_TOOLS.md) covers applying, building and installing.

## Choose the smallest useful test

| Driver Hub entry | INIT default | Motor permissions and end condition |
| --- | --- | --- |
| Calibration Hive Camera (No Motors) | No execution row | In the **TeleOp list** (no 30-second timer). Never maps motors or odometry. Continuous camera readiness until STOP. |
| Calibration Primary Shot Only | LIVE | No drive. LIVE enables launcher and feed. Starts without a Hive UP check within the primary window, then finishes the volley and stops. |
| Calibration Secondary Shot Only | LIVE | No drive. LIVE enables launcher and feed. Waits for UP, one volley, then DONE; 27 s limit. |
| Calibration Garden + Return | LIVE | No launcher or agitator in any setting. LIVE adds collection intake. Returns to original S and stops; no shot/park. |
| Emergency Primary Shooter + Garden | LIVE | Shoot, collect on one forward garden pass, return to S, shoot again if UP, then park. 30 s cutoff. |
| Emergency Secondary Shooter + Flower | LIVE | Wait for UP, shoot, drain the nearby flower with two swings and two cleanup cycles, return to S, shoot again once settled and at speed, then park. 30 s cutoff. |
| Beta Primary Shooter - Hero | LIVE | Runs the primary garden route with its own saved tuning profile. |
| Primary Shooter - Angled Left | LIVE | Profile `primary-angled`. One leg 8 in away, 10.5 in left. Aim 12.7° right, shoot, turn to the garden, return, check UP and park INNER. |
| Secondary Shooter - Angled | LIVE | Profile `secondary-angled`. Move 8 in away, 10.5 in right. Aim 10.5° left during travel, settle, wait for UP, shoot, visit the flower, return and park OUTER. |
| Beta Primary Shooter - Fast | LIVE | Primary garden plan with its own saved profile and faster defaults: garden entry 20.32 cm forward / 116 cm left (8 in off the end wall, about 3 in short of the side wall), 2.5 s feeds, and one nudge back onto the shot spot if the return stops 0.5-3 in off it (gives up after 1.5 s and parks as before). Why: [cycle-time research](research/cycle-time.md). |
| Beta Primary - Angled Garden | LIVE | Untested on the robot. After touching the side wall it moves about 2 in off it, enters at 11 degrees, then straightens at the end wall. Check **Garden entry angle deg** and **Corner gap to side wall in**. Count the balls, especially the one next to the side wall. |
| Beta Primary - Side Flower | LIVE | Untested on the robot. Drains the flower on the left when looking at the hive. Check drainer alignment. Adjust **Side flower lineup forward cm** along the wall and **Side flower lineup left cm** toward it. |
| Beta Secondary Shooter - Out of the Way | LIVE | Wait for UP, shoot, move to the starting-end/side-wall corner, and leave for the outer parking slot when the estimated park drive plus margin remains. Shares the secondary's saved settings. |

**Match and Beta Test INIT:** First row, left = RED or right = BLUE. Check the target IDs before START.

### v75 checks before using a beta

- Angled Garden and Side Flower use the angled primary's shooting and parking plan. Until saved separately,
  each inherits its non-pickup settings, including the saved first feed time. Check the
  effective times at INIT. Count the load even if parking interrupts the return feed.
- **Angled Garden** checks side clearance, inward travel and final heading. The default
  **Largest end gap after entry in** is 5.75 measured by odometry from the starting wall.
  A blocked or crooked entry can trigger one square retry with up to 3 in of backoff
  when at least 3.5 s remain beyond the live park reserve. Look for `GARDEN_RETRY` and
  the reason in the report. A failed retry or too little time ends pickup and starts the return.
- **Side Flower** lines up at the same distance from its wall as the secondary. It uses
  the same two left-right cycles and two forward-back cycles. Only Side Flower checks
  travel from lineup to contact. Contact before **Minimum flower approach cm** (12)
  or reaching **Maximum flower approach cm** (33) ends the attempt. The robot raises
  the drainer and clears the site without shaking. Check `insertion_cm` or the out-of-range
  distance in the report. These limits are initial estimates. Verify them on the field.

The three isolated motor tests use the same controller/settings as the full autos. They still need
Pinpoint READY and correct motor names. Each motor test starts LIVE. The table lists the outputs each test can run.
Camera-only testing needs just the configured Limelight and the Hub; it does not need Pinpoint.

Place the robot at the shooting mark before pressing INIT and keep it stationary while Pinpoint
zeros its position and heading. Wait for READY. If you move the robot to a new starting spot,
press STOP and INIT again to use that spot as the origin.

## Before the hive is available

1. Apply/build/install the patch. Verify the current build label at INIT.
2. Mount the Limelight 3A rigidly on the forward turret, looking toward the hive, with negligible camera
   roll. Measure tiles to **lens center**; 15.5 inches is the default, not a substitute for measuring.
3. Connect USB-C on the Limelight to the Hub's blue USB-A 3.0 port. Configure it as `limelight`.
4. Default pipeline 4: AprilTag **36h11**, tag size **82.55 mm / 3.25 in**, full 3-D results. Record exposure,
   resolution and downscale. Use the camera INIT row if you use another pipeline index.
5. On the Mac, use the printed tags to check IDs, camera connection and interruption/recovery.
   A print at arbitrary height is not a real-hive calibration. A Mac alone cannot run an FTC OpMode;
   computer tests exercise Java logic, while the camera web page exercises live image detection.
6. Once the Hub is available, use Calibration Hive Camera (No Motors) to enter measured lens height in INIT and
   confirm IDs after START. Do not calibrate to a print at the wrong physical height.

## Camera INIT: measure once, edit without switching modes

D-pad up/down selects one of eight rows; left/right changes it. Triangle restores **one selected
row**. Square saves the camera rows on the Hub. Camera reset is deliberately separate from route
reset. START uses the displayed settings even if not yet saved.

| Camera row | Default | What to do |
| --- | --- | --- |
| Lens height | 15.5 in (camera moved up, 2026-12-09; was 11.75) | Measure floor to lens center. |
| UP tag height | 50.7 in | The center used by the classifier. Replay of v28 and v29 return frames favored 50.7 in. Verify on a visibly UP cell from the shooting spot. |
| DOWN tag height | 35.6 in | Measure on the physically DOWN cell when practical. |
| Tilt up | 31.6 deg (robot, 2026-11-17) | Refit after START with Square if the mount moves, then validate and save with Cross. |
| Sideways correction | 0 in (v38, camera straightened) | Fitted with tilt if at least 10 accepted frames see all four tags. |
| Pipeline / band / max sideways | 4 / +/-3 in / 12.5 in | Keep unless field evidence supports changing them. |

Enter measurements rather than rounding them to the nominal field values. The tilt fit absorbs a
lens-height error where it was fitted: with the lens entered 1 in wrong, heights read correctly at
the fitting distance and about 0.5 in off at 1.5 times that distance (error = lens error x
(1 - distance / fitting distance)). The DOWN check at the same spot cannot see a lens-height error;
the check at the other start can. A DOWN height mismatch points at the UP/DOWN tag-height entries
(a 1 in UP-entry error shows as 1 in on DOWN) or at the tag size setting (a 10% pose-scale error
shows as about 1.4 in), not at the lens. Fix the measurements in this menu and repeat calibration. **There is no automatic DOWN-height
rewrite**: changing it to fit a bad camera estimate can conceal a calibration problem.

## First calibration: one mode, three short captures

Place the robot at the **primary start**, back against the end wall, front camera/launcher toward
the hive. Make the near cell physically UP. Confirm the printed tag IDs belong to that cell:
red primary **34-37**, blue primary **42-45**. For the sideways fit, see all four tags with the
launcher centered on the cell: the v43 primary start, 1 in from the center seam. Do not use the secondary offset start to fit the sideways correction.

1. START **Calibration Hive Camera (No Motors)**. Confirm the *Our cell* and *Tags* lines against the real
   hive. The camera test can identify any cell; the operator must verify this is the near cell.
2. With the cell **UP and still**, press **Square** once. Hold still for three seconds.
   `CANDIDATE` means the displayed tilt/sideways numbers are in use but not saved. At least 20
   distinct solved frames spanning one second are required; rejected solves never count. Per-tag
   spread is checked so inconsistent tags cannot cancel into a convincing average.
3. Keep it **physically UP**. The label defaults to UP; press **Circle**, hold still three seconds.
   Expect `PASS: physical label and production detector agree`.
4. Tip that same cell **DOWN**, let it settle, press **D-pad right** to label it DOWN, then **Circle**.
   Expect PASS if its tags are visible. If all its tags disappear, fresh empty camera frames can
   report **BLOCKED ONLY**: no permission observed, not a positive DOWN detection or height check.
   A disconnected/frozen camera cannot satisfy this check. Visible inconsistent heights are a
   rejection, not a hidden-DOWN pass.
5. Press **Cross**. It saves only after both labeled checks succeed on the current profile and
   cell. It saves exactly the rounded values you previewed. STOP / INIT / START to verify reload.

Square always starts a new candidate version and clears both old checks. A rejected new fit
returns the display to the settings used at START; an older candidate is not left saveable.
Repeating a check revokes that state's previous pass if the repeat fails. Triangle forgets the
cell and both check results; use it after moving to another start. Save a good candidate **before**
moving. At another start, validate the saved mount; do not automatically refit it.

| After START | Action |
| --- | --- |
| Square | New three-second tilt fit; cell must physically be UP at primary start. |
| D-pad left / right | Label the next check physically UP / DOWN. |
| Circle | Three-second check against that label, using the production detector. |
| Cross | Save current profile after both labeled checks. |
| Triangle | Forget cell/checks after moving to another start; retains current mount. |

The screen updates four times a second while the detector runs every loop. This persistent mode
shows **IsHiveReadyForShot**, the camera gate only. It does not claim the launcher is at speed or
the robot is settled. The actual shot tests check those additional conditions.

## Field validation, without repeated installs

At each intended shooting start: identify the correct cell while UP, do labeled UP and DOWN
checks, then leave the mode running for the following tests. Secondary IDs: red **30-33**, blue
**38-41**. Use Triangle after changing starts; keep the robot square and correctly placed.

- Tip the hive 20 times. **Zero false UPs** while physically DOWN or tipping. Allow the detector's
  confirmation delay before expecting UP. A frame that shows our tags between the bands removes
  permission on that frame; frames that show no tags at all keep it for up to 0.20 s after the
  last sighting. Write down any tip where the tags vanished without a between-bands reading.
- Cover our tags while the other hive stays visible. Read UNKNOWN / false, never permission from
  the other hive. Unplug/replug the camera and verify recovery needs fresh confirmations.
- Move the robot roughly one inch and a few degrees around the shooting position. Verify UP still
  works. Restore the exact starting placement before motion tests.
- Rock slowly through a tip. Verify UNKNOWN in the transition. Recheck with launcher vibration
  during the stationary shot test; static-camera success alone does not establish live reliability.
  The shot modes log a `HIVE` line for every new camera frame while shooting (tags seen, height,
  state, feed, launcher speed). Pull logcat after a LIVE shot test: a drop in `tags=` right after
  `feed=true` means our own balls or vibration hide the tags.

A height transform remains valid across position/yaw changes **only with a level chassis, rigid
mount, negligible unmodeled roll, and correct tag pose scale**. Recalibrate after moving the mount,
changing lens height, or changing pipeline geometry/resolution/downscale. Confirm at each event.

## Fast motor-testing loop

1. For a camera-only check, use **Calibration Hive Camera (No Motors)**. To simulate the preload
   logic on the laptop, run `bash tools/ftc.sh test`.
2. **Primary shot ONLY, LIVE:** small batch, clear shot area, someone on STOP. No drive output.
   Starting feed needs settled odometry and measured launcher speed at or above 96% of target.
   Repeat at the secondary start in secondary shot ONLY, which also requires more than 1 s of confirmed UP.
3. **Empty lane, LIVE:** use the actual collection auto to verify both 180° turns and parking.
   Calibration Garden + Return lacks the turret robot's turnarounds. Use it only for legacy path checks.
4. **One load, empty pickup lane:** count all four exits and check turn clearance before staging pickup.
5. **Full primary / secondary, LIVE:** integrate after the isolated tests work. First run with
   small batches. Record when PARK starts and whether the robot arrives before the 30 s cutoff.
   The trace records the last phase and pose if the timer interrupts travel.

Motor tests use the regular INIT menu: D-pad row/value, LB/RB jump five, Triangle resets one row,
Square saves. **Circle resets route values only, keeping camera settings.**
All three practice modes
share their corresponding primary/secondary saved settings with full autos; a saved route/feed
edit applies to both. Review the CHANGED and UNSAVED lines every INIT.

## Session reports and promoting results

Camera capture outcomes and saves are recorded automatically in
`/sdcard/FIRST/pollen-hive/reports/camera-*.txt`. Each motor run writes its run type, settings,
phase/state/feed changes, elapsed time and measured pose; the return/finish event includes the
return error relative to S. Reports are best-effort; a write failure is shown and never authorizes
feeding. Detailed live `PollenHive` lines remain in the Robot Controller log. Reports do not
infer actual pickup count or automatically score an unlabeled 20-tip test: record those manually.
Pull the settings and reports once after the session:

```bash
adb connect 192.168.43.1:5555
session_dir="$HOME/Desktop/pollen-hive-$(date +%Y%m%d-%H%M%S)"
adb pull /sdcard/FIRST/pollen-hive "$session_dir"
python3 tools/hive-promote-defaults.py "$session_dir"            # preview
# Only after the numbers are proven on the field:
python3 tools/hive-promote-defaults.py "$session_dir" --write
bash tools/test-pollen-sequence.sh
ftcgradle :TeamCode:testDebugUnitTest :TeamCode:assembleDebug
git diff
# Commit the intended defaults, then install/push through the usual workflow.
```

Pull the Robot Controller log too (see [operating manual](POLLEN_AUTONOMOUS.md#robot-log)).
Record build/commit, physical cell IDs, lens/UP/DOWN measurements, pipeline settings, false-UP count,
pickup count, return error, and cycle time. Settings files contain overrides, not full snapshots;
keep the commit with the reports. Execution is never promoted; review any forced RED/BLUE side.

## How height and readiness work

Limelight camera coordinates are x right, y down, z out of the lens, in metres. Convert the tag's
vertical displacement to inches after rotating by measured camera pitch:

`tag height = lens height + (z*sin(tilt) - y*cos(tilt)) / 0.0254`

The camera is mounted on the turret; that changes viewing direction, not this vertical transform.
The state classifier requires the accepted visible tags of our locked cell to agree. A state
needs at least four distinct frames showing our tags over 0.15 s, and expires 0.20 s after the
last new frame or the last frame that showed our tags. A contradicting observation (between bands,
tags that disagree, the other state) revokes UP immediately and restarts confirmation. A new frame
without our tags (ball in flight, blur, glare) is not a contradiction: it neither counts nor
resets, until 0.20 s have passed since the last sighting. Uncalibrated, invalid, missing or inconsistent
observations produce UNKNOWN. Only UP grants camera readiness. Camera input rejects wrong pipeline,
invalid poses, duplicate IDs, stale SDK results and excessive total image latency.

The hive MATCH run opens on Alliance. Choose left RED or right BLUE every INIT and read back the tag range. Triangle clears that row. Circle restores route defaults, retaining the match choice and camera. Square saves route and camera. The alliance is saved separately for TeleOp. If you omit it, collection autos fall back to detection and TeleOp retains the old color. Out of the Way can block. There is no Execution row.

For the actual row order use sheets [8](drive-team/8-beta-primary-angled.md), [9](drive-team/9-beta-secondary-angled.md), [11](drive-team/11-beta-pickups.md) and [12](drive-team/12-beta-roles.md). Launcher P/F are 150/14.5. A launcher speed saved with a recognized pre-v70 header is ignored. Check CHANGED for other saved values. The default aim offset is **+2 in left**.
Alliance and shooter role select the eligible cluster. Its measured tag heights determine UP and DOWN.

In calibration, Side AUTO locks the nearest eligible cell after four consecutive fresh observations. Primary
allows cells 34/42, secondary 30/38; RED or BLUE forces the appropriate one. Losing observations
before identification now restarts its count. An established lock survives the garden trip.
Secondary INIT uses the production detector. Primary shooter INIT shows the configured target
without checking its state. Use the camera-only mode to check UP or DOWN before a run.

## Calibration Garden + Return route, derived from the saved repo layout

The source of field measurements is [POLLEN_FIELD_LAYOUT.md](POLLEN_FIELD_LAYOUT.md), especially Zones and Game pieces. Nominal red primary start is `(X,Z)=(-12.74164098,61.585)` inches. Garden ball centers are approximately `(-69.31,69.3), (-66.42,69.3), (-63.53,69.3), (-60.64,69.3)`. Blue uses the 180-degree rotated setup, with identical relative route settings.

![Default garden approach and return](POLLEN_HIVE_GARDEN.svg)

Route forward = toward hive from START; route left = left while looking at hive. **All distances are centimeters, absolute robot-center coordinates from START.** Heading 0 is the starting chassis orientation (front toward wall, rear toward hive). The v9 garden route keeps heading 0 throughout: back clear, strafe sideways, drive forward to collect, then retrace the corridor.

| Point/action | Field X,Z (in, red) | Route forward,left (cm) | Heading |
| --- | --- | --- | --- |
| S: shooting start | -12.742, 61.585 | 0, 0 | 0 |
| A: clear end wall | -12.742, 55.585 | 15.24, 0 | 0 |
| D: intake alignment | -60.585, 55.585 | 15.24, 121.522 | 0 |
| E: collect toward wall | -60.585, 60.585 | 2.54, 121.522 | 0 |
| Return | E → D → A → S | same points in reverse corridor | 0 |

The chassis keeps its starting orientation throughout. A→D is one sideways move; no turning waypoints are used. D/E leave the body's left edge 1 inch from the side wall; E leaves its front edge 1 inch from the end wall. The intake runs only for D→E and the collection hold; launcher and agitator stay commanded off throughout the garden. The robot backs out before crossing back to the shooting position. It does not reset odometry during the cycle.

**Intake reach is the remaining mechanical assumption.** At E, the leftmost ball center is 8.725 inches left of the robot centerline. A centered mouth would need about **17.45 inches of usable width** to cover all four centers at once, plus appropriate reach into the ball row. A narrower intake can collect fewer balls on this route. The code cannot confirm ball count. Measure the actual intake envelope/reach and test with balls before claiming a four-ball pickup. The footprint checker assumes the entire robot, including intake, fits within 18×18 inches.

The geometry check (run by the computer tests and at INIT) samples translations at most 0.1 in apart and turns at one-degree steps against the repo's fixed obstacle envelopes, walls and alliance midline. It doesn't account for partners, scattered pieces, build tolerances or odometry error. Test the route with an empty robot and stop if the path differs from the drawing.

## Route and timing defaults (`PollenHiveSettings.ROUTE`)

Correct invalid settings before START. Square rejects invalid routes. A collection run can substitute defaults at START. Check the report for warnings.
or the midline), or promote saved changes into the code. The robot log's START line lists every value.

| Setting | Default |
| --- | --- |
| Start delay | 0 s; secondary waits for an actual UP, not a guessed partner delay |
| Match first / second agitator feed | 3 / 3 s for collection routes except Fast (2.5 / 2.5 s). Calibrations and Make Room use their existing feed rows. |
| First-shot window | 5 s in Calibration Primary Shot Only. Collection primary preloads have a 3 s speed timeout. |
| Launcher | 1060 ticks/s with the weighted flywheel |
| Travel / turn / pickup drive power | 0.60 / 0.40 / 0.20 |
| Match travel and park power | 1.00 for collection routes, which ramp and brake at the route targets |
| Park drive estimate s | Angled trial values 4.1 s primary, 2.0 s secondary. Straight 5.46 s primary and Hero, 3.47 s secondary. Recheck direct travel from first PARK through settled stop on this robot. |
| Collection intake / hold | Full power during pickup. Calibration hold defaults to 0.50 s. |
| Shooting intake / agitator | 1.00 / 1.00 in the Match autos and Hero. Practice and Make Room can also run full intake while driving. |
| Pause feed below launcher % | 0 (off), all hive modes. During a volley the agitator holds while the launcher is below this % of its target and restarts at 96 %, so each ball leaves near full speed. The volley clock keeps running. For accuracy A/B tests in Calibration Primary Shot Only (try 92). |
| Clear-out s after volley | 3 s, all collection autos. After a volley finishes, the agitator and launcher keep running together this long while the robot drives on (or waits to park), so leftover balls leave before collecting. One time for both, so the agitator never feeds a stopped launcher. The roller stays off until clear-out ends. The park deadline cancels it. 0 turns it off. Range 0-6 s. |
| Clearance forward / first turn left / garden turn left | 15.24 / 43.836 / 108.822 cm |
| Pickup left / forward | 121.522 / 2.54 cm |
| Legacy Garden + Return headings | Fixed 0°. Full collection routes turn to the wall and back. Side Flower faces 90° left for pickup. |
| Execution / Side | LIVE / choose RED or BLUE each Match and Beta Test INIT |
| Park | On. Angled primary skips PARK CLEAR. Angled secondary uses only the final leg from its spot. |
| Make room corner forward / left | 2.54 / -128.41 cm: 1 in off the scoring-end and side walls (CAD); reached via Park1 forward to clear the flower |
| Park by (working) s / Park by (idle) s | Collection autos target a finished park at 29 / 27 seconds from START. D-pad in 0.5 s steps from 20 to 30. The earlier of the two applies at idle. Read effective times on INIT. |
| Park margin s | Make Room keeps its 1.0 s margin. Collection autos convert an older saved margin to a working target of 30 minus the margin. |

The Calibration Garden + Return route is about **6.48 s** by the existing drive estimate. Collection autos use the wall-contact collection routines, separate entry waypoints, and their own collection settings in INIT. [Collection practice](POLLEN_COLLECTION_PRACTICE.md)

## Timing and autonomous behavior

- The angled secondary starts camera confirmation only after settling at the first shot spot, as on the v73 robot. Its return volley skips the camera check.
- Primary preloads skip the Hive UP check. The primary return shot and the secondary's first volley require more than 1 s of continuous confirmed UP to latch permission. Before the latch, losing UP restarts the timer. After the latch, the camera continues reporting through the volley.
- Primary can also start its first volley after the spin-up timeout. Once started, feeding continues through camera changes and speed dips for the configured duration.
- In earlier field traces, the last clear velocity dip came 2.11 s into the primary preload and 1.68 s into the return volley. The 3 s settings shorten the feed window while leaving margin for those events. Count all balls on the next field run because velocity alone cannot confirm the last ball cleared.
- Since v33, after each volley in collection autos, the **clear-out** keeps the agitator and launcher running 3 s together while the robot leaves (**Clear-out s after volley**). Travel may overlap clear-out. If the robot arrives early, it waits with the roller off. Flower outbound keeps the drainer up until lineup. Balls it fires while the robot moves may not score; the point is an empty robot before collecting. Both stop on the same tick, so no ball is pushed into a stopped launcher. The park deadline cancels the clear-out. Before v33 the launcher and agitator were commanded off on the departure tick.
- Collection starts after clear-out without requiring flywheel spin-down. Intake runs at pickup. Below 300 ticks/s, the agitator can advance pollen at 0.25. The launcher can pre-spin on return. After successful flower pickup, the final intake dwell overlaps the return (1 s by default).
- Collection speed checks accept 96% or 90% after 3 s of spin-up. A primary preload can also feed on its timeout. A positive speed reading together with an agitator command during first feed is required for pickup. This cannot confirm four exits.
- If a watched intake or agitator stalls, both can reverse. Check [diagnostics](POLLEN_HIVE_DIAGNOSTICS.md).
- On return the angled autos aim at the calculated shot heading. Settling normally takes 0.3 seconds. A turnaround holds its spot with small drive corrections (v62) and can finish up to one inch from its planned center. Old readiness is discarded while traveling and during the correction. Fresh observations reconfirm UP. Our cell stays locked.
- Primary waits for fresh UP on return. Secondary skips that recheck. The [park plan](POLLEN_MATCH_STRATEGY.md) can interrupt either. Subtract the direct park estimate (or longer planned travel with heading recovery) plus remaining approach legs and settling. Check `park_plan` and `park_reserve_s` at departure. The 30 s cutoff stops the collection auto in any phase.
- An unavailable or uncalibrated camera prevents only the hive-gated volleys.
- **Match collection autos (v62) do not quit while they can still drive.** A loop gap resumes the same leg. With no Pinpoint position the robot stands still and goes on when it returns. A failed leg is tried once more, then the robot parks; a failed park leg waits 0.5 s and retries at up to 0.6 power until the 30 s cutoff. A moved robot is zeroed again in INIT after 1 s still, and START is always the route's zero. With no alliance chosen the camera picks our cell. Look for `WARNING` lines in the report. They still cannot run without the drive motors, launcher, intake, agitator or Pinpoint connected at INIT.
- Practice modes and Beta Out of the Way keep the strict rule: a 0.25-second control-loop gap, invalid odometry, lost Pinpoint READY status, stuck drive/turn or route failure latches a stop. There is no guarantee of finishing parking if the robot runs slower than the estimates; the deadline still wins.

## Code and verification

`IsHiveReadyForShot` is the state detector; `PollenHiveCalibration` captures/validates;
`PollenHiveCalibrationSession` manages the current candidate and check results. `PollenHiveCheck`
is the motor-free UI. `PollenHiveAuto` has MATCH, SHOT_ONLY and GARDEN_RETURN run types; hardware
limits are also enforced in `PollenHiveOpMode`. Settings and routes remain in `PollenHiveSettings`
and `PollenHiveRoute`. `PollenHiveStore` writes overrides and compact reports.

Computer regressions cover the wrong-state fit, impossible solves, per-tag disagreement, duplicate
frames/minimum span, hidden versus disconnected DOWN, candidate resets, cell identification,
settings and primary/secondary/practice simulations. The camera decoder has 13 real-JSON checks.
The v32 desktop verification included Android unit tests and debug APK assembly. The park-margin tests exercise the predicted timing on the computer. Field timing still depends on actual travel speed and wall contact.
