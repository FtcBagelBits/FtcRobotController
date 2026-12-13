# Pollen code reference

**Student rebuild** — Use the [current map](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pollen/README.md)
for the three match modes and shared settings. Earlier classes and routes below are historical.

Shared working instructions: [AGENTS.md](../AGENTS.md). Commands and desktop setup:
[Desktop tools](DESKTOP_TOOLS.md). This reference describes the established Odo/TeleOp code;
for the hive modes on `meet_3_mods`, also read [hive testing](POLLEN_HIVE_TESTING.md),
[benchmarking](POLLEN_HIVE_BENCHMARK.md) and [diagnostics](POLLEN_HIVE_DIAGNOSTICS.md).

## What this is

FTC team **31452** (FtcBagelBits) robot code for the 2026-27 **BIOBUZZ** season. It is a fork of
the *FIRST* Tech Challenge SDK (`FtcRobotController` **12.0**). The build produces one Android app
(`com.qualcomm.ftcrobotcontroller`) that runs on the REV Control Hub.

- `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`: all team code. Changes go here.
  - `pollen/`: this season's robot, **PollenBot**: autonomous modes, INIT menus, odometry driving.
  - `pedroPathing/Constants.java`: Pedro Pathing and Pinpoint settings.
  - `lox/`: last season's robot (Lox, DECODE 2025-26). Kept so it still runs; leave it alone.
- `TeamCode/src/test/java/.../teamcode/pollen/`: computer tests for `pollen/` (`PollenTests` runs them all).
- `FtcRobotController/`, `build.common.gradle`, `build.dependencies.gradle`: the upstream SDK.
  **Do not edit**; they are replaced wholesale on SDK updates. Team build changes go in `TeamCode/build.gradle`.
- `docs/`: start at [docs/README.md](README.md). The drive team's printable guides are in
  [docs/drive-team/](drive-team/README.md).
- `tools/`: desktop commands (`ftc.sh`), tests, downloads and analysis, and diagram/guide generators.

## Established Odo and TeleOp modes

| Driver Hub name | What it is | Who uses it |
| --- | --- | --- |
| **Emergency Odo Shoot + Park** | Shoots the preloads, drives to the inner parking slot using odometry | Drive team, primary fallback |
| **Emergency Odo Supporting Shooter** | Waits 12 s for the partner, shoots, parks in the outer slot | Drive team, supporting fallback |
| **PollenBot** (TeleOp) | Driving, intake, R1 shoots, L1 reverses the launcher | Drive team |
| Emergency Odo Park | Drive straight only (no shot), measured with odometry | Testing, or the launcher is broken |
| Calibration Angled Primary | **Experimental.** Emergency Odo Shoot + Park with an angled shot: two legs to a spot off the wall and to the side, turn the launcher toward the hive, shoot, turn back, park (on hold since v11: the robot now shoots straight from the wall; it still runs, front facing the hive) | Programmers, until it has been tried on a field |
| Emergency Timed Shoot + Park / Emergency Timed Supporting Shooter / Emergency Timed Park | The same three jobs with timed driving (no odometry) | **Emergency only:** a match where the Pinpoint is not working |
| Calibration Odometry | Pinpoint wiring and settings test ([docs/ODOMETRY_BASELINE_TEST.md](ODOMETRY_BASELINE_TEST.md)) | Programmers |
| Calibration Pedro Pathing | Pedro pose on the Panels dashboard, plus a short test path (A also spins Lox's `flywheel` if the robot has one) | Programmers |
| Calibration Launcher | PollenBot's launcher, intake and agitator on their own, with the TeleOp's buttons, INIT menu and feed rule | Programmers |

`lox/` holds `MecanumOpMode`, `BioBuzzOpMode` ("Lox"), `BB2DecodeOpMode` and their helpers: older
robots' code (DECODE 2025-26). They share some hardware names but nothing else with PollenBot. Leave
them alone unless asked. `TeamCode/.../teamcode/readme.md` is the student-facing list of what's live.

Every Pollen and Odo mode shows a build id on the INIT screen (`PollenConfig.BUILD`, currently
`pollen-hive-v75` on this branch). **Bump it whenever behavior changes**, so the drive team can confirm which code is installed.

**Which way the robot faces.** Since `pollen-hive-v58` (Dec 11 2026) the robot shoots out of its
FRONT: a turret zip-tied forward, with the Limelight on top of it
and the intake on the same end. Every full hive route starts with the robot's back against the end wall and
its front to the hive (`PollenFacing.START_BACK_TO_HIVE = false`). From `pollen-odo-v11` to v57 the
launcher shot out of the back and the robot started front to the wall (`true`). Because the intake now
faces the hive at the start, the hive autos turn around in place before collecting and again after
(`PollenFacing.COLLECT_HEADING_RAD`, `PollenHiveRoute.withTurn`); see [turret baseline](POLLEN_TURRET_BASELINE.md).
Routes, leg angles, menus, budgets, the field-route checker and the robot log stay in **route
directions** (as if the robot faced the hive: x forward toward the hive, y left). `pollen/PollenFacing`
is the only code that knows the robot is turned around: each autonomous OpMode passes the Pinpoint
pose through `PollenFacing.routePose` and its output through `PollenFacing.wheelPowers`. Keep it that
way: a new autonomous OpMode must use both, and nothing else should flip signs. TeleOp, Calibration Launcher,
Calibration Odometry and Calibration Pedro Pathing are unaffected.

## Hive modes on meet_3_mods

| Driver Hub name | Purpose |
| --- | --- |
| Calibration Hive Camera (No Motors) | Camera detection and calibration |
| Calibration Hive Pipeline Benchmark | Camera-only pipeline comparison with recorded results |
| Calibration Primary Shot Only / Calibration Secondary Shot Only | Isolated stationary shooting tests |
| Calibration Garden + Return | Isolated collection route and return |
| Emergency Primary Shooter + Garden / Emergency Secondary Shooter + Flower | Hive-aware autonomous modes; use the testing guide before running |
| Beta Primary Shooter - Hero | Primary garden route with independent INIT settings |
| Secondary Shooter - Angled | Match, `secondary-angled`. Confirm UP after settling, then use the end flower when time allows. |
| Primary Shooter - Angled Left | Primary garden route from an angled shot spot, own settings file `primary-angled`, rows `shotLeftIn`/`shotAwayIn`, aim from `PollenFieldGeometry.aimDegrees` (`PollenHiveRoute.angled`) |
| PollenBot Circle shot (v55) | Circle aims (`PollenHiveAim`), sets the launcher by distance and feeds (`PollenCircleShot`); when the camera cannot see our cell it aims and measures by odometry from where the camera last saw it (`PollenHiveAnchor`, AIM rows `source=ANCHOR`). AIM rows `SHOT_START`/`SHOT_SPEED`/`SHOT_FEED`/`SHOT_DONE`/`SHOT_CANCEL` record each shot. INIT rows **Circle feed s** (0 = aim only), **Circle base ticks/s**, **Circle ticks/s per in farther**, **Circle base distance in** |
| Calibration Hive Aim | PollenBot TeleOp started at the primary start; Circle aims by camera (D-pad left) or odometry (D-pad right); AIM rows compare both (`PollenAimCalibration`, `PollenHiveAim`). Its screen also shows the **Camera sideways correction** that would center the cell: with the robot carefully centered at the primary start, put that number in the camera row (default 0 since v38; 2.62 before the camera was straightened) |
| Beta Primary Shooter - Fast | Primary garden route, own settings file `primary-fast`, closer garden entry, 2.5 s feeds, one return nudge (`PollenHiveRoute.fast`) |
| Beta Primary - Angled Garden | v75. Enters at 11 degrees toward the side wall and straightens at the end wall. One square retry if blocked and time permits. Own file `primary-garden-angled`. Until saved, inherits `primary-angled` settings except pickup rows. |
| Beta Primary - Side Flower | v75. Uses the secondary flower sequence rotated to the side wall with approach travel limits (`PollenHiveRoute.Pickup.SIDE_FLOWER`). Needs the drainer servo. Own file `primary-side-flower`, first settings as above. |
| Beta Secondary Shooter - Out of the Way | Shoot, wait in the starting-end/side-wall corner (phases ROOM, WAIT), then park with the configured margin |

The two angled match autos use `PollenHiveAuto`. Primary shoots first and checks for UP
before the return volley. Secondary checks for UP after settling for its first volley and can shoot on
return without a second camera wait. A pickup can supply TeleOp even when no return shot
fits. See [match strategy](POLLEN_MATCH_STRATEGY.md) before changing feed or pickup timing.
The turret turnarounds reserve one inch for drift. Since v62 a turn corrects its position while
it rotates; past one inch it drives back before turning on, instead of ending the auto. A settled
turn within that radius can finish. `PollenHiveAuto.motionFailed` holds the retry-then-park rule. Translation still uses the half-inch arrival tolerance.

## Hardware configuration names (PollenBot)

These must match the active configuration on the Control Hub. A typo compiles fine and fails on the robot.

| Name | Device | Notes |
| --- | --- | --- |
| `frontLeft`, `frontRight`, `backLeft`, `backRight` | Drive motors | Names and directions in `PollenConfig.DRIVE_NAMES` / `DRIVE_REVERSED`. `pedroPathing/Constants` has its own copy; Calibration Odometry reports whether they match |
| `pollenLauncher` | Launcher motor (`DcMotorEx`) | Velocity in ticks/s; 28 ticks per revolution (1180 ticks/s = 2529 RPM) |
| `intake`, `agitator` | Feed motors | |
| `limelight` | Limelight 3A camera | Used by the hive modes; configured in `PollenHiveCamera` and the benchmark |
| `odometry` | goBILDA Pinpoint, on I2C | Name set in `pedroPathing/Constants`. The forward-rolling pod goes in the **X** port |
| `pollenDrainer` | Drainer servo, Control Hub **servo port 0** | PollenBot, flower collection and the secondary autos; shooting can command partial clearance |
| `turret` | Mechanically fixed forward | No active control. Calibration Turret disabled. |

Ports are set in the hub's robot configuration (Driver Hub, Configure Robot), not in code: the code
finds each device by name. Configuration `BOB` on 2026-12-10 had the ports above.

Older robots also use `flywheel`, `coreHex`, `servo`, `leftDrive`, `rightDrive`, `leftIntakeServo`,
`rightIntakeServo` and `Webcam 1`.

## How the established Odo/timed autos work (short version)

- **INIT edits, START freezes.** Every auto shows a menu (D-pad selects and edits rows; Triangle
  restores the defaults). START locks it. Settings are remembered until the app restarts; the
  start delay resets every INIT.
  The first INIT line, **ROUTE**, says which route will run. Details: [docs/POLLEN_AUTONOMOUS.md](POLLEN_AUTONOMOUS.md).
- **B's buttons:** the default and Triangle give the full shoot-and-park route. Circle and Square do
  nothing (Square loaded the full route before `pollen-odo-v5`; Circle's leave-the-wall move was removed in v6).
- `PollenSequence` runs a list of steps without blocking, with a time budget checked at INIT and
  a hard stop at 27 s. There are five kinds of step (`Kind`: DRIVE, SHOOT, MOVE, TURN,
  ZERO_ODOMETRY) and one short method per kind; a new kind of step gets its own method the same way.
- One feed rule, in `PollenFeedRule`: feed when the launcher reads 96% of target or the spin-up time
  is over, whichever is first. TeleOp, Calibration Launcher and established Odo/timed autonomous shots use it (hive modes differ as described above). The Supporting
  Shooter modes use only the timer (`Step.shootAtSetTime`), so they never feed before the time
  agreed with the partner. Keep `launch()` in the TeleOp and in Calibration Launcher the same. An odometry
  leg that runs out of time more than 2 in from its end, or stops making progress, stops the
  whole route: it never starts the next leg from an unplanned spot.
- TeleOp shot tools (v56), all pure Java with computer tests (`PollenShotTest`): `PollenShotLog`
  (numbered shots, D-pad RIGHT/LEFT balls-scored marks), `PollenShotLight` (gamepad 1 light bar),
  `PollenLauncherWatch` (spin-up time and per-ball dips), `PollenLauncherPidf` (the launcher gains
  for every OpMode, optional battery-corrected F), `PollenAgitatorBackOff` (agitator backwards at
  spin-up, off by default). With default INIT rows TeleOp and Calibration Launcher send the same
  motor commands as before (simulated side by side, every loop). `tools/shot-chart.py` reads the
  SHOT rows.
- `PollenAutoLog` writes each shoot-auto run to RobotLog (see [Desktop tools](DESKTOP_TOOLS.md)). It is pure
  Java with computer tests, and it can never throw: logging must not stop the robot.
- **Odo modes** drive each leg to a measured end point (`PollenOdometryDrive`). They square
  against the start wall first, then zero the odometry. Leg cm/angle are real distances. Timed
  modes turn the same numbers into drive times. See [docs/POLLEN_ODOMETRY_AUTOS.md](POLLEN_ODOMETRY_AUTOS.md).

## Pedro Pathing and odometry: current status

- `com.pedropathing:revhub:3.0.2` and `com.pedropathing:tuning:1.0.3`, declared in
  `TeamCode/build.gradle`, from Maven Central. AutoTune also pulls `dev.frozenmilk.sinister:Sloth`
  from `repo.dairy.foundation`. Pedro 3 is a rewrite: Pedro 2 code found online
  (`FollowerBuilder`, `com.pedropathing.geometry.Pose`, ...) has to be translated, not copied.
- **The Odo autos use only Pedro's `PinpointLocalizer`** (the pose). They drive with the team's own
  simple controller. **Pedro's path follower is not used yet**: the Foresight constants in
  `Constants.java` are placeholders from Pedro's docs, measured on someone else's robot.
- **AutoTune is not set up.** Its web UI (`http://192.168.43.1:10158`) needs `pedroPathing/Tuning.java` and
  `pedroPathing/procedures/`, which are **not in this repo**. To tune, copy them from the
  [Pedro Quickstart](https://github.com/Pedro-Pathing/Quickstart) (versions above), changing only the `package` line.
- Pinpoint settings (`Constants.localizerConfig`) were copied from Lox. On PollenBot, pod directions
  and distances were checked with Calibration Odometry after swapping the pod cables. The pod **offsets** are still Lox's
  (156, -81 mm). A turn test on vinyl suggested about (167.8, -67.6); remeasure on field tiles before changing them.
- **Panels** dashboard (`http://192.168.43.1:8001`, `com.bylazar:fullpanels` from bylazar's Maven
  repo) is why `compileSdk` is 36 and the app is ~76 MB. It draws Lox mirrored. That is a drawing
  fix in `PedroLocalizationTest.REVERSE_XY`; never fix it by changing encoder or motor directions.

## Older robots (`lox/`)

- `MecanumOpMode` owns `MecanumDriveTrain`, `Launcher`, `Camera` and `Auto` (time-based).
  `BioBuzzOpMode` (Lox) pairs with `MecanumDrive`. `BB2DecodeOpMode` is a monolith for a two-motor tank robot.
- Helpers take a concrete OpMode type (`MecanumDriveTrain(MecanumOpMode)`), so they don't move between robots.
  Motor directions differ between `MecanumDrive` and `MecanumDriveTrain` because the robots are
  wired differently. Don't "harmonize" them.
- `Launcher` and `BB2DecodeOpMode` hold tuned shot constants and PIDF gains (`P = 265`, `F = 14.098`).
  They are data from a flywheel tuner (not in this repo).
- AprilTag vision: `AprilTagProcessor` + `VisionPortal` on `Webcam 1`; `Camera` wraps it; tag 20 is the blue goal.

## Pollen drainer integration (pollen-hive-v14)

This build combines main's run recording and rehearsal markers with the drainer branch.
PollenBot now requires a servo named `pollenDrainer`. During a run, D-pad Up/Down nudges
its commanded position by the selected step per press; A toggles between the selected up and down positions.
Lowering the drainer commands full inward intake. Small position adjustments keep the last
state until a nudge reaches or passes the opposite preset. The driver strafes with the left stick.
Raising the drainer (Cross, or Square since v44) returns intake control to the triggers and enables L1 launcher reversal.
Manual inward agitation peaks at 0.25 by default (adjustable up to 0.50). R1 shooting uses the configured feed power.

The INIT menu adds Drainer up position (default 0.45), Drainer down position (0.02),
and Drainer step (0.01). D-pad Up/Down selects a row; Left/Right edits up/down by 0.01
and step by 0.002 per tap. Positions stay within 0–1; step stays within 0.002–1.
Triangle restores defaults, settings are remembered until app restart, and START locks
settings and commands the selected up position. The servo does not move during INIT.
Since v39 PollenBot has no rehearsal markers: L1 is the unjam button (Square before v39); Square raises the drainer (v44); Triangle does nothing after START.

The separate `Calibration Drainer Servo` OpMode moves only the servo for calibration. It uses the same hardware name
and controls, with the same three INIT settings, defaults and increments as PollenBot. Its INIT
menu contains only the drainer rows. Settings are remembered separately for each OpMode
until the app restarts. The test's up/initial default is now 0.45 (previously 0.60).

Cross toggles full intake with the drainer. During shooting an up request moves 20% down to clear the shot (0.364 by default). Check `PollenServoWatch` and `DRAINER` events for command and total servo current. Full flower runs disable pickup when the servo is missing at START. Isolated Flower Drain needs it. See [collection practice](POLLEN_COLLECTION_PRACTICE.md).

`PollenFlywheelBrake` can brake after 1.5 s. `PollenJamClear` can reverse intake and agitator together in collection autos. See [diagnostics](POLLEN_HIVE_DIAGNOSTICS.md).

## Calibration Turret (disabled)

**Historical test reference only. The turret is zip-tied. Keep this OpMode disabled.**

Turns one turret left and right and uses no other hardware, so it can run with only the turret
plugged into the Control Hub. It looks up the configuration name `turret` as a Motor, then a
Continuous Rotation Servo, then a Servo, and shows which it found on INIT (or how to add it).

INIT rows: Turret speed (default 0.30, 0.05 per tap, 0.05 to 1.00) and Direction (NORMAL or
REVERSED; use REVERSED if LEFT turns the turret right). D-pad Up/Down selects, Left/Right edits,
Triangle restores defaults; settings are remembered until the app restarts. Nothing moves during INIT.

After START every left/right control works, so the team can compare them; the first pressed in
this order wins: D-pad Left/Right (half speed), L1/R1 (full speed), right stick left/right
(proportional), touchpad finger left/right of the middle (proportional). Full speed means the
Turret speed row.

- Motor: BRAKE, raw power. Telemetry shows encoder ticks, ticks/s, the lowest and highest ticks
  seen (Triangle zeroes them at the current spot, for finding left/right limits) and motor current.
  If the turret is told to turn but the encoder reads under 5 ticks/s for 0.75 s, power is cut and
  the controller rumbles until every turret control is released. The stall cut only works after the
  encoder has counted at least once, so without an encoder cable there is no stall protection.
- Continuous rotation servo: power only, no feedback.
- Servo: the first press sends it to 0.50 (the middle), then it moves 0.5 per second at full speed,
  clamped to 0.0-1.0, and holds when released.
  A third INIT row, Servo range, sets how far 0.0 and 1.0 turn the servo: WIDE (default) sends
  500-2500 us pulses through `PwmControl.setPwmRange` at START, STANDARD sends the SDK's 600-2400 us
  default for the Servo configuration type. WIDE matches the full range goBILDA 2000 series and
  REV Smart Robot Servos accept; use STANDARD if the servo buzzes or strains at the ends. Positions
  measured under one range do not carry over to the other (0.50 stays the middle). The Driver Hub
  in use (Dec 2026) offers only Servo and Continuous Rotation Servo, so the range is set in code.

There are no soft limits yet: nobody has measured the turret's range. Use the range telemetry to
measure it before any match mode drives the turret.
