# PollenBot student cleanup and handoff

2026-12-13, Codex cloud pass on the team Mac’s v87 handoff. Branch `codex/pollen-student-cleanup` from `main` at `1b655b7`. **Trying · v88 implemented and computer-tested. Robot checks pending.**

## Start here next session

**[reported] Lev, December 13.** Keep PollenBot, Primary Flower Auto, Secondary Shooter - Angled and the full debugging and recording system. The intake, agitator and shooting mechanism will change before the next use. A movable turret is planned. Students need a small baseline they can read, change and measure. Remove unused code first. Intermediate breakage is acceptable. Test the key parts together at the end.

**[reported] Lev, December 13.** Minimize operator work and deployments. Prefer simple
actions and downloaded diagnostics. Keep adjustments available in INIT. Recover in ways
that protect scoring when a match goes off plan. Put the reusable instructions where
every agent can find them in the [root README](../../README.md).

**[repo] Current handoff, Codex cloud, December 13.** Read [AGENTS.md](../../AGENTS.md),
[team strategy](../../README.md#rebuild-instructions-for-students-and-agents),
[constraints](../TEAM_CONSTRAINTS.md), [student guide](../POLLEN_START_HERE.md) and
[short trials](../REBUILD_CALIBRATION.md). The numbered sections below are the original plan.
The current source label is `pollen-hive-v88`. The installed label is unknown.

**[repo] Readability pass after 6b20c97, Claude cloud, December 21.** [Bob Lab](../../sim/README.md)
is 1.5. World.step() and PollenPractice read top to bottom, and recorded values have names.
Profile R now keeps the sticks and R1 when the Pinpoint is lost, and finishes Circle's turn after
R1 or L1, as PollenBot does. The field shows the real loading zones. Robot changes are comments
only, so the source label stays `pollen-hive-v88`.

**[repo] Question for the team.** Should R1 or L1 also stop Circle's turn? Today
PollenBot.launch() cancels only the shot, so the chassis can turn for up to 3 s while R1 feeds.
The right stick stops both. The [TeleOp sheet](../drive-team/3-teleop.md) tells the driver to
cancel Circle with L1 after a fifth ball.

**[repo] Bob Lab 1.6, Claude cloud, December 22.** Runs can start with the last 30 seconds or with
the robot's own Primary or Secondary AUTO. Flowers, gardens and points match the manual. The
flywheel dips, coasts and brakes as recorded. No robot code changed.
[tested] Median AUTO phase error 0.12 s against ten Primary and six Secondary recordings.

**[inferred] Check Circle up close before the next event.** From the Primary spot Circle asks for
about 920 to 970 ticks/s. The team found 1000 soft there. On December 12, 8 of 67 Circle volleys
asked for less than 1000. The [test and the evidence](../../sim/docs/HANDOFF.md#auto-and-circle-disagree-about-launcher-speed)
are in the simulator handoff.

**[inferred] Next for the simulator.** Fill in ball counts in the run notes. They would replace the
guesses for flower pickup and shot success. Loose balls do not roll or get pushed yet.

**[repo] v88 from dfd75f8, December 13.** The driver loop keeps the button map
and the order of actions. PollenDriverMechanisms shares commands between the
driver and the stationary launcher trial. Change setup in PollenHiveHardware.
STOP explicitly zeros mapped motors before closing the driver logs. Battery
sampling continues even if the recorder fails. PollenDriverAim handles the camera,
pose and controller light. PollenDriverLog gathers SDK readings. PollenTeleOpRecorder
owns the file and event format. INIT row definitions now carry their own label,
step and limits. No changes to directions, gains or measured speed defaults.

**[repo] Match paths.** Route nodes now take radians throughout. The planner
finishes the route once it finds a legal turnaround. Removed the unused collection
flag and the execution setting. Preserve LIVE in traces for older readers.
The [flower trial](../REBUILD_CALIBRATION.md#5-calibration-flower-drain) and both
match plans allow separate roller settings. The new key keeps an old unused
override from activating. Full power remains the baseline. Recheck it on the rebuild.

**[tested] Codex cloud, December 13.** The [student trace](../POLLEN_START_HERE.md#follow-one-circle-press-into-the-download)
matches the first recorded Circle attempt in `teleop-20261203-174804`. Across
December 3 the [reader](../../tools/shot-chart.py) found 25 starts, 20 feed commands,
14 completed sequences, 10 cancellations, one restart and two separate refusals.
The files provide no driver score for those attempts. Keep scores unknown.
Synthetic tests cover separate R1 and Circle numbers, score corrections and
incomplete runs. See [recording details](../POLLEN_LOGGING.md).

**[tested] Integrated checks, Codex cloud.** Computer suite, Android unit tests and
debug APK assembly passed. All 1,764 simulated recovery runs parked. Both tip sweeps matched the results before the route
cleanup. Primary parked at 28.78 s with no tip. Secondary parked at 28.82 s
with an early tip and 26.84 s with no tip. Model only. No connection, installation
or physical test.

| [repo] Implemented | Where to continue |
| --- | --- |
| Removed 16 registrations and the retired route controllers | Three match modes, ten calibration or diagnostic modes, two separate legacy Lox modes. See the [code map](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pollen/README.md). The existing printed competition guides are historical |
| Unified the match routes | PollenHiveRoute.Plan selects the flower and geometry. PollenHiveAuto.Step decides what to do. Follow act, checksHive, finishVolley and motionFailed. A missing or failed drainer skips collection. Missing vision blocks only the gated shot. Lost pose stops driving while time still counts |
| Simplified driving | PollenBot.loop shows the order. PollenManualLauncher shares R1/L1 decisions with practice. PollenFacing owns wheel mixing. Keep logs and driver feedback |
| Added short calibration loops | Paired spins, verified camera fit, drainer movement and current checks. INIT edits, shared named profiles and a calibration-summary.md in stopped downloads. No automatic updates from observations |
| Updated offline tools | The shot chart follows Circle’s TeleOp base. The default promotion preview reads the two live profiles and camera. Practice profiles stay separate. Never promote automatically |

**[repo] Download follow-up after 578f7bf.** Read `teleop-summary.md` for Pinpoint
gaps, including any initial time waiting for READY. The first failure and next READY
sample bound each reported interval. If the file ends first, recovery is unknown.
No APK change. [tested] Codex local, December 13, synthetic repeated, recovered,
initial and unfinished gaps passed. No installed build checked.

**[repo] Driver recovery, v87 after 7554830.** [PollenDriverPose](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pollen/PollenDriverPose.java)
retries temporary read errors or invalid readings every 0.25 s. Drivers can keep steering.
It reports loss and recovery once per outage, clears stale coordinates and forgets old
cell locations. A valid position restores heading. A fresh sighting restores the camera
reference. A device that never opened at INIT remains unavailable for the run. No change
to autonomous recovery or measured settings.

**[tested] Codex local, team Mac, December 13, source v87.** Computer suite, 15 Android
test groups and debug APK assembly passed. PollenOdometryTest covers turn wrap, read
errors, calibration status, invalid numbers, recovery timing and clearing old coordinates.
No connection, install or robot test. Installed label unknown.

**[repo] Second pass after 313ea9f, Codex local, December 13.** PollenHiveHardware
now owns the common setup for the match motors. PollenBot and Calibration Launcher
share the INIT display, R1/L1 decisions and trigger rules. The launcher trial
uses the same reduced inward agitator power as driving (0.25 at full trigger by
default, previously 1 in practice). Its unused drive row became the intake agitator
row. The setting remains local to practice. No gain, launcher target, direction or
measured calibration default changed. Wheels, intake and agitator in driver mode
now explicitly use the same open-loop power mode as auto. PollenBot records the
arm settings before START logging and uses one pose reading for controls and logs.

**[repo] Feedback.** [Calibration Launcher](../REBUILD_CALIBRATION.md#4-calibration-launcher)
logs settings, commands, voltage, current and speed every 50 ms plus a result at release.
The downloaded summary includes completed volleys and flags an unfinished feed.
Calibration CSVs are kept separate from match traces. Dips cannot establish scoring.

**[tested] Codex local on the team Mac, December 13, source v86.** Computer suite
including the new trigger checks, simulated calibration reports and fake downloads
passed. All 15 Android test groups passed and the debug APK assembled. Repeated both
default routes and tip sweeps with the same default and no-tip times as v85 below.
No robot connection, installation or field test. Installed label unknown.

**[tested] Codex local on the team Mac, December 13, source v85.** The computer suite
passed, including simulated faults, synthetic calibration traces, a fake download and ZIP,
run-history and desktop tool tests. Android unit tests passed (15 groups) and the debug APK
assembled. Both route sweeps completed. Default park completion remained Primary 28.78 s
and Secondary 28.82 s. In the no-tip simulation Secondary waited, skipped pickup and parked
at 26.84 s. These are modeled commands. No connection, installation or physical test.

**[inferred] Next steps.** After the rebuild, verify hardware mapping and servo clearance
before powered trials. Start with the first three [calibration runs](../REBUILD_CALIBRATION.md),
download after STOP and compare repeated estimates. Old flower-specific down overrides
are retired. Review the shared drainer profile before driving. Test tighter camera settings
on labeled data before changing the defaults. Verify scale independently if needed. Check
the load after each volley and confirm parking on the field. Recalibrate mechanism values
on the new hardware. Keep the turret disabled. Do not assume a drive motor, launcher,
intake, agitator or Pinpoint can be missing from a full match setup. Use isolated checks
while the rebuild is incomplete.

**[inferred] Next session.** After the first rebuilt trials, replay a canceled
and a complete Circle attempt from the same starting mark. Check how the
recorded roller power, speed and feed timing compare with what the driver saw.
Revisit brake, back-off and jam behavior from that evidence. Keep lost-pose
and park recovery tests when simplifying further.

## Original plan and baseline

**[tested] Baseline only, Codex local, December 13.** Source label `pollen-hive-v84`. Computer suite, Android unit tests and debug APK assembly passed. Default route simulations finished at 28.78 s for `primary-side-flower` and 28.82 s for `secondary-angled`. These are comparisons for later edits. No connection, install, installed label check or field test. Local run-history edits and competition notes are outside this handoff. Remote sessions can start from this branch alone.

## 1. Remove the extra paths first

**[repo]** At `1b655b7`, [TeamCode](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/) has 31 enabled OpMode annotations. The three entries in group 1 are the agreed match set. Some v75 guides still describe a garden primary. The current primary uses the side flower.

**[inferred] Proposed first cut** — retire 16 entries. Keep 3 match entries and 10 calibration or diagnostic entries. The two legacy Lox entries stay separate under the existing repository rule.

| Action | Driver Hub entries | Reason |
| --- | --- | --- |
| Keep | PollenBot, Primary Flower Auto, Secondary Shooter - Angled | One driving mode and two plans to teach |
| Keep | Calibration Odometry, Hive Camera (No Motors), Hive Aim, Drainer Servo, Flower Drain | Measure each retained device and check how they work together |
| Keep | Calibration Launcher, Primary Shot Only, Secondary Shot Only | Isolate mechanism behavior and check the two different camera decisions |
| Keep aside | Calibration Hive Pipeline Benchmark, Pedro Pathing | Preserve debugging tools outside the main reading path |
| Remove | All five Beta entries, including Original Garden, Angled Garden, Hero, Fast and Out of the Way | Neither retained route visits the garden or waits in the corner |
| Remove | All eight Emergency entries, including timed, old Odo and straight hive routes | Retire the older route engines and their menus |
| Remove | Calibration Angled Primary, Garden Pickup, Garden + Return | These exercise older plans. Keep any shared measurement or reporting code |

**[repo]** The [primary](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pollen/PollenHivePrimarySideFlowerAuto.java) and [secondary](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pollen/PollenHiveSecondaryAngledAuto.java) share the flower sequence. `PollenFacing.wheelPowers` still calls `PollenSequence`. `PollenHiveMotion` still needs `PollenOdometryDrive`. The primary can inherit non-pickup overrides from `primary-angled` when its own file is absent.

**[inferred]** Extract the shared wheel math before deleting the old sequence. Keep the `PollenFacing` conversions. Trace references through tests, the route simulator, field checker and log readers before pruning old shooting, parking, timed-drive tuning and mat-trial code. Preserve old recording readers and effective saved values. Never erase Hub files. Leave `lox/`, disabled hardware alternatives and commented-out code alone.

## 2. Make each match plan easy to tell aloud

**[inferred]** Replace the boolean combinations in `PollenHiveRoute` and the overrides in `PollenHiveOpMode` with two named plans and one shared sequence. The student should be able to find these differences on one screen.

| [repo] Question | Primary Flower Auto | Secondary Shooter - Angled |
| --- | --- | --- |
| When must our cell be UP? | On return | Before the first volley |
| Where do we collect? | Side flower | End flower |
| Where do we park? | Inner slot | Outer slot |
| Which settings file? | `primary-side-flower` | `secondary-angled` |

**[inferred]** Show the normal order in one place. Drive to the spot, settle, check the cell when required, feed, clear, collect if allowed, return, try again and park. Name the conditions that interrupt this sequence. Keep the park deadline, recovery, uncertain-load protection and STOP easy to find. Keep calculated chassis heading separate from the camera's UP decision.

Remove garden phases and retries, Fast's nudge, corner waiting, Hero profiles, unused waypoint rows and obsolete execution choices in live code. Preserve motor restrictions in calibration and simulation. Replace `v[8]` with `turnPower` and similar names. Give each setting one definition with units, default, bounds and saved key. Build INIT rows from the settings that mode actually uses. Retain fresh alliance choice, visible overrides, adjustable behaviors and LIVE match starts.

## 3. Make PollenBot the student starting point

**[repo]** [BioBuzzStarterbotOpMode.java at the baseline](https://github.com/FtcBagelBits/FtcRobotController/blob/1b655b7/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/BioBuzzStarterbotOpMode.java) is the 1,096-line PollenBot entry. It also handles aim calibration, recording, telemetry and driver feedback. `LauncherTestOpMode` asks maintainers to synchronize two copies of `launch()`.

**[inferred]** Give the Java entry a recognizable PollenBot name. Keep the Driver Hub name and both auto preselects. Make the loop read like a checklist.

1. Read gamepad 1 and sensors once.
2. Decide how to drive and what each mechanism should do.
3. Apply commands once, with clear rules for conflicting buttons.
4. Show feedback and record what happened.

Put the button map beside the loop. Keep device names and directions in one hardware setup. Give drive, intake, agitator, drainer, launcher and aim short, named methods. Share the mechanism decisions with calibration. Keep units in names and explain why an unusual rule exists. Move version history to notes. Avoid adding a framework or a second set of settings.

**[inferred] Rebuild feedback loop.** For each new mechanism, change one named setting, exercise it in isolation, compare command with observation, and use the same control code in PollenBot. Keep current, velocity, position where available, camera observations, timing, faults, rumble, lights, shot marks, reports, traces and offline tools. A servo command does not establish the arm's actual position. Record the operator's observation too. Keep formatting and file I/O in helpers. Preserve timestamps, event order, fields, sampling rates, storage limits and failure handling. Let students follow one button from press through command to the matching log row.

## 4. Replace guesses with measurements

**[inferred]** Let the normal path use a single calibrated setup. Keep validation at setup and handle lost readings separately. Do not invent new measurements. Record each measurement, units, date and hardware revision before adopting it.

| Device | [repo] What needs review | [inferred] What to verify before retiring a workaround |
| --- | --- | --- |
| Pinpoint | `pedroPathing/Constants.java` still uses offsets from Lox. Timed drive has a separate floor model. | Retire the timed model with those routes. Use the [odometry baseline](../ODOMETRY_BASELINE_TEST.md) for straight travel, strafe and turns both ways on tiles. Keep startup zero, drift checks and missing-pose recovery. |
| Limelight | `IsHiveReadyForShot` has a strict calibration path and an auto median rule with 3 extra inches above the UP band and two forgiven frames. | Refit the mount, label UP and DOWN at both spots and replay turning, obscured and stale frames. Compare missed and false UP results before unifying the rules. Preserve cell identity and frame freshness. Occlusion still happens after calibration. |
| Drainer | TeleOp owns the presets. Collection can override down separately. Shooting clearance uses 20% of travel. | Establish named up, clear and down positions on the rebuilt mechanism. Verify both flower approaches. Share the presets across driving, practice and auto. Keep missing-servo handling. |
| Rebuilt mechanisms | `PollenConfig` calls the forward offset an estimate and Circle's distance slope a guess. Existing jam, brake, clearance and speed rules refer to the old hardware. | Isolate these rules for replacement. Keep the measured data and diagnostics. Recheck each rule on the new hardware. Leave the turret disabled until the mechanical and position checks in the team constraints are resolved. |

**[inferred]** Review the old “shoot anyway” branches, weak-drive timing and blocked-turn exceptions as separate behavior decisions. Calibration alone cannot resolve obstruction, lost vision or a jam. Keep a visible reason for each recovery and a route to park.

## 5. Integrate and test once

**[inferred]** One writer at a time in the shared checkout. Suggested ownership follows the pass numbers. The coordinator owns integration, the build label, student reading guide, operator docs and final verification. A remote reviewer can check coverage and readability without editing the same files.

- Update `PollenTests`, `tools/test-pollen-sequence.sh`, simulator mode names, saved-setting tests and documentation with the removals. Preserve coverage for shared helpers. Rebuild affected printable guides.
- At the end run `bash tools/ftc.sh test`, both retained `routes` simulations including late or missing UP, `bash tools/ftc.sh gradle :TeamCode:testDebugUnitTest :TeamCode:assembleDebug` and `git diff --check HEAD`. Report any broken parts explicitly.
- Check gamepad controls, conflicting inputs, both alliances, missed pickup, lost pose, invalid frames, park cutoff, STOP and old/new log decoding. Have a student locate the drainer setting and explain why Secondary waits. Physical checks belong to the operator after the rebuild.

## Handoff protocol

**[reported] Lev, December 13.** Push handoffs to the remote branch before stopping so another session can continue without the Mac.

**[inferred]** Check available usage at pass boundaries. Leave time for a handoff before the limit. Append the completed pass, files changed, known breakage, checks run or deferred and the next concrete edit. Commit only project work for this effort, push to the existing origin branch and verify the remote tip. Leave unrelated changes alone. Follow [repository rules](../../AGENTS.md) for sessions without local Git access.

## Decision log

- 2026-12-13, Codex local — **Proposed**. Inventory and baseline complete. Lev confirmed the three match modes, full diagnostics, rebuild scope and end-only testing. All removals are pending.

- 2026-12-13, Codex local — **Trying**. [reported] Lev approved implementation. [repo] The v85 handoff above supersedes the proposal. [tested] Computer and Android verification complete. Field checks remain open.

- 2026-12-13, Codex local — **Trying**. [repo] v86 adds shared motor setup and launcher diagnostics. [tested] Laptop checks passed. Next steps are in the handoff above.

- 2026-12-13, Codex local — **Trying**. [repo] v87 recovers from temporary TeleOp Pinpoint failures. [tested] Computer and Android checks passed.

- 2026-12-13, Codex local — [repo] Added Pinpoint gap reporting to the stopped download. No robot change.
