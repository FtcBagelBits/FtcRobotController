# PollenBot student cleanup and handoff

2026-12-13, Codex local on the team Mac. Branch `codex/pollen-student-cleanup` from `main` at `1b655b7`. **Proposed. No robot code changed.**

## Start here next session

**[reported] Lev, December 13.** Keep PollenBot, Primary Flower Auto, Secondary Shooter - Angled and the full debugging and recording system. The intake, agitator and shooting mechanism will change before the next use. A movable turret is planned. Students need a small baseline they can read, change and measure. Remove unused code first. Intermediate breakage is acceptable. Test the key parts together at the end.

**[inferred] Next task after plan approval** — start pass 1 below. Read [AGENTS.md](../../AGENTS.md) and [team constraints](../TEAM_CONSTRAINTS.md) first. The current turret stays disabled. This plan gives no instruction to install or operate the robot.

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

**[repo]** [BioBuzzStarterbotOpMode.java](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/BioBuzzStarterbotOpMode.java) is the 1,096-line PollenBot entry. It also handles aim calibration, recording, telemetry and driver feedback. `LauncherTestOpMode` asks maintainers to synchronize two copies of `launch()`.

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
