# Bob Lab 1.3 · Simulator handoff

Run the commands in [the driver guide](../README.md). The simulator is a local Java desktop tool. Robot operation, Gradle and FTC SDK deployment are separate. Review the checkout history for the latest timing choices. Smoke-test with a fresh demo from the rebuilt JAR.

## What changed

- **Geometry stays local.** The installer accepts the private ZIP or a V4 mesh. LocalModel checks size and SHA-256 before serving a mesh through the authenticated loopback session. Source and public JAR contain no mesh. The renderer in web/cad.js uses the local assembly when available. The 2D footprint is the outline of the full model. Its wall-gap reading does not change collision response.
- **Flight model.** Setup.releaseHeight is in inches. The 12-inch estimate replaces a 16-inch assumption above the exported model. World and Brain share the vertical rise and gravity. Each release carries start, end, height, dt, gravity and feedMs into review. Feed duration includes the command tick. Flight begins at the recorded start tick with the existing discrete integration convention. No flight measurement on the rebuilt robot has been made. Measure ball center height, horizontal offset and timing before using these comparisons for design decisions.
- **Rendering.** Shots use the same full precision initial position and realized velocity as World. The alternative position translates this realized arc to fit the original opening. It cannot model a new steering response. Browser rendering is schematic without WebGL 2 or a validated local asset. The CAD upper rotates around an inferred axis. Pitch remains fixed in the supplied pose.
- **Testing.** Run bash sim/run.sh test, node sim/tests/teleop.cjs and the Python browser.py and driver.py scripts under sim/tests. Run cad.py after the private install. The three browser checks use Playwright and Chromium. Set CHROMIUM if needed. The JAR supports demo, replay, frames, batch and compare. Re-record example tapes for this version. Never change timing just to restore an old score.

## Earlier design notes

These describe the starting simulator architecture. Use the current checkout, release metadata and driver guide for live defaults.

## Scope and evidence

| Milestone | Working here | Still open |
|---|---|---|
| S0 | Java engine, browser, keyboard, gamepad API, direct compilation of shared decisions, deterministic input replay | Physical PS5 and Mac/Windows checks. Standard controller mapping only. |
| S1 | Two-minute one-hive drill, A–D profiles, review, faults, finite pollen and a four-ball cap | Validate intake geometry, spin-up and feed delays. No actual robot measurements were made. |
| S2 | Delayed camera frames, partial visibility, motion compensation, hood, tip event, per-ball feed, release cancellation on loss of permission | Calibrate geometry, timing, controller behavior and scatter. Scripted partner tips are interventions, not a driving second robot. |
| S3 | Headless runner, paired experiments, input tape, NDJSON frames, CSV, private v88 input import with recorded pose overlay | Check real recordings, label outcomes, calibrate on held-out sessions. No measured probability yet. |
| S4 | Field overhead, alliance switch, simplified opening and later cells | Four robots, physical contacts, flowers, AUTO, real match phases, field-calibration toss cases, rules and referee logic are open. |

## Code map and boundaries

- **Source linkage.** The desktop build passes the checkout's TeamCode sources to javac. The actual v88 PollenFacing.mix, IsHiveReadyForShot detectors, PollenHiveAim.bearing and PollenConfig.BUILD are used. Compiling a dependency does not mean every method runs. The simulator does not execute the FTC SDK, Pedro localizer, PollenBot OpMode, PollenCircleShot sequencing or either match AUTO. Profile A is an approximation of the layout. The experimental Brain never controls hardware.
- **One loop.** World.step receives one Input. Simulate sensor capture, deliver delayed frames, call Brain with estimated pose and feedback, apply the real mixer, advance four 5 ms steps, service feed and intake, then resolve arrivals. The control period is 20 ms. Camera exposure every three ticks is an assumption. Live render uses same-origin HTTP POST requests of 1–8 ticks each. No autonomous server clock runs when the client disconnects. Each tab has its own session. Closing the tab leaves Java running until Quit or Ctrl+C.
- **Coordinates.** Inches in a centered plan view, x right, y toward audience, heading 0 up, positive clockwise. The top cell is red 30 / blue 38 and bottom is red 34 / blue 42. The exercise always starts on the bottom side even for blue. The second hive is a visual reference. Translation into synthetic camera space uses metres, x right, y down, z forward. Frame identity is synthetic. Sensor age is derived from ticks. Real TeleOp log axes are forward, left and CCW. recording.js rotates them around the first READY observation.
- **Acquisition.** Vision samples ideal tag centers on one side at a time. The simulated camera follows measured turret yaw and keeps a fixed pitch. Two independent v88 detectors identify the active side. Tracker uses stored odometry and lens direction at capture. Profile A preserves the simple tag mean. B–D correct the assumed offsets by ID. The field prior begins aligned at INIT. There is no pixel decoding. The tag positions, visibility cutoff, noise and field geometry are approximate. Synthetic unseen targets, late frames and dropout do not establish real Limelight performance.
- **Physics and controls.** World assumes a centered outlet. Drive acceleration is bounded. The chassis obeys perimeter limits. Loose balls use a rectangular intake, with another chance after the retry delay. Balls can overlap the chassis. Launch uses a simplified arc, chassis translation, scatter and a rectangular height/entry check. No spin, drag, rim bounce, obstructions, explicit RPM curve, measured motor lag, or individual impact loads. The estimated "settled" counter increments on a successful crossing. It cannot distinguish bounce-outs. The opening requires three delivered pollen, later cells eight. Those thresholds model only the nominal field guide cases. Partner tips flip the cell without supplying partner balls. The live score counts deliveries, not points.
- **Limits.** Ball count and mechanism feedback are exact in the prototype. Simulate count uncertainty before proposing a hardware design. A loss of automatic permission can stop a pending feed. The simulator cannot recall a ball already released. Readiness is a tunable index. The controller starts with the wheel spinning up and can time out with balls in flight. The pilot sees the whole field and changes route by profile. Multiple profiles therefore change more than one variable. Do not infer a hardware gain from the example scores alone.

## What to hand another collaborator

Keep the original checkout, read its AGENTS.md and current handoff first, and coordinate one writer per file. Use the source in sim/ after applying the mail patch once. Avoid reapplying it or extracting a stale copy over edits. Keep generated files under sim/build. The local update kit is private. Keep its contents outside Git. Regenerate the JAR after any source edit.

| Workstream | Files | Next acceptance test |
|---|---|---|
| Driver and tester | web/app.js, style.css, tests/browser.py | Confirm PS5 buttons on Mac and Windows, blur, unplug, and manual resume. Save a 30 s tape plus a screenshot of the same frame. |
| Camera and odometry | Vision.java, recording.js | Match logged frames with known poses on both sides. Validate signs, actual per-ID offsets and time alignment. Repeat with half the tags covered. |
| Control logic | Brain.java, Checks.java | Add isolated fixed-velocity B/C comparisons and a motion limit at release. Separate tag correction from turret choice. Compare actual velocity feedback with requests. |
| Mechanics | World.java, Setup.java | Fit drive speed, intake timing, shot duration and error to one measured session and evaluate a different session. Test frame-step convergence and load uncertainty. |
| Experiments | Pilot.java, Report.java, experiments.py | Add a matched path independent of profile, randomized loose-ball arrangements and blind driver trials. Record the seed and each override. |
| Integrator | Main.java, launchers, docs, review | Pin the tape version on any dynamics or format change. Merge one change at a time and rerun all tests. Keep the Android build independent. |

**Most useful next work** — reproduce the included run, then benchmark a real 30-second driving drill against simulated elapsed time and stop distance. Revisit the chassis model before trusting scoring comparisons. Synchronize model changes with the person testing the camera. No team accounts, credentials or online services are required.

## Test and reproduce

1. From the checkout root run `bash sim/run.sh test` or `sim\\run.cmd test`. The Java tests cover detector behavior, timeouts, motion, cancellation, blue and red tags, bad input, capacity, wall and turret travel, and full-round replay across profiles.
2. With optional Node installed, run `node sim/tests/teleop.cjs`. For browser testing use Python Playwright with Chromium and run `python3 sim/tests/browser.py`. Set CHROMIUM to a full browser path if needed. Screenshots go to sim/build/evidence. Run the browser test with no active driver session.
3. After a build, `python3 sim/experiments.py` writes 13 conditions × 30 seeds × 4 profiles to sim/build/sensitivity. The summary contains mean deliveries plus adjacent pair differences and 95% t half-widths. These intervals capture variation over simulator seeds only.
4. Run the team's `bash tools/ftc.sh test` and, with Android SDK available, `bash tools/ftc.sh gradle :TeamCode:testDebugUnitTest :TeamCode:assembleDebug`. Keep laptop checks, field evidence and simulator results separate. A successful simulator run cannot verify the robot.
5. Keep sessions reproducible with the exact source revision, .bob tape and the JAR or its checksum. A .bob file is UTF-8. Line 1 contains the engine and robot build labels, line 2 holds the settings, and each later row is forward, right, turn, input bits. Bit flags are intake 1, reverse 2, auto 4, manual 8, tip 16, hide tags 32, partial 64, lose odometry 128 and jam 256. A tape recreates outputs from inputs. It does not embed its engine. The replay digest is a smoke check of tape, final frame and events.

## Interaction contract

Use `frames` for full NDJSON snapshots. Each tick includes pose, sampled odo, hive (face, transition ticks, settled count, needed, tips, partner tips), motion (vx, vy, yaw rate, distance), aim (yaw, hood, modeled speed, desired field heading, range, index), goal (yaw, hood, speed, predicted time), cam (mask, cluster, sign, age, state, estimated pivot x/y, raw bearing, correction), balls (loaded, picked, sent, scored, missed, blocked), motor (intake, pending, cooldown, jammed), wheels, reason, notes and floor and airborne locations. All derived measurements are estimates. Use the private CSV importer for debugging with known alignment only.

For a bug report give one reproducible seed, exact profile line, tick, expected vs observed behavior, screenshot or short video and the smallest synthetic tape that demonstrates the issue. Keep real logs and media private unless the team explicitly agrees to share them.
