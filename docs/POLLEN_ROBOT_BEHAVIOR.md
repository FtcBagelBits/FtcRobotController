# PollenBot tested behavior on competition tiles

What the current PollenBot hardware has actually been measured or seen to do,
kept apart from what the code only predicts. Field geometry is in
[POLLEN_FIELD_LAYOUT.md](POLLEN_FIELD_LAYOUT.md); how the drive models are
built from these numbers is in [POLLEN_MAT_CALIBRATION.md](POLLEN_MAT_CALIBRATION.md).

As of build `pollen-mat-v9` (October 24, 2026), **only two autonomous settings
have run successfully on the robot: A's defaults and B's Triangle defaults.**
Every other route, the MAT_TRIAL drive model and the TeleOp INIT menu are
checked in software only. Add every new physical result to this file.

## Status by feature

| Feature | Settings | Physical status | Evidence |
| --- | --- | --- | --- |
| A: Pollen ROBOT Park (now Emergency Timed Park) | 2.00 s forward at power 0.20, delay 0 | Run successfully | Team report; endpoint not recorded |
| B: Shoot + Park, Triangle | 1250 ticks/s, feed 10 s, 60.96 cm at +25.87 deg, power 0.20, baseline model | Run successfully | Team report; endpoint and shots not recorded |
| PollenBot TeleOp, untouched menu | launcher 1250, feed at 1200 ticks/s or 3 s after R1, drive 100% | Feed stopped working Oct 24 under the old speed-only gate; v8's speed-or-timer feed not yet run | See "Feeder stall, October 24" |
| Launcher spin-up | 3 s before feeding | Team-measured | Basis for the fixed spin-up in auto and TeleOp |
| Leg 3 defaults | B Square 172.47 cm at +17 deg; C 97.96 cm at -81.85 deg | Team-chosen on the field, Oct 24 | Endpoints not recorded here; the drive model predicts different endpoints |
| B, Square field route | 3 legs, MAT_TRIAL, power 0.25 | Not run | Software tests and CAD route checker only |
| C: Supporting Shooter | flush start, 2 legs, MAT_TRIAL, power 0.45 | Not run | Software tests and CAD route checker only |
| MAT_TRIAL drive model | interpolated from the trials below | Not validated | Built from trials whose setup is partly unknown |
| TeleOp INIT menu (changed values) | other launcher speeds, drive % | Not run | Software tests only |

## Robot facts used by the code

| Fact | Value | Status |
| --- | --- | --- |
| Footprint | 18 x 18 in (45.72 cm), modeled as a filled square | Team report; intake and bumpers not measured |
| Drivetrain | 4-wheel mecanum; `frontLeft` REVERSE, `frontRight` FORWARD, `backLeft` FORWARD, `backRight` REVERSE; BRAKE; no encoders used | Code; matches the team's tested TeleOp |
| Mixer | wheel = forward +/- strafe +/- turn, normalized if any exceeds 1 | Code |
| Launcher | `pollenLauncher`, REVERSE, RUN_USING_ENCODER, PIDF 40 / 0 / 0 / 12.5 | Code (goBILDA StarterBot values) |
| Launcher units | ticks/s; the code comment converts 1250 to about 2678 RPM (28 ticks per revolution) | Code comment |
| Feed | `intake` FORWARD and `agitator` REVERSE, BRAKE | Code |
| Launcher position | assumed on the robot centerline | Assumption; not measured |
| Localization | none in Pollen code: timed, open-loop moves; no heading correction | Code |

## Drive measurements on competition tiles

### Forward, known power and time

| Power | Seconds | Measured cm | cm / (power x s) |
| ---: | ---: | ---: | ---: |
| 0.25 | 1.0 | 32.6 | 130.40 |
| 0.25 | 2.0 | 68 | 136.00 |
| 0.25 | 3.0 | 105 | 140.00 |
| 0.50 | 1.5 | 113 | 150.67 |

The coefficient grows with run time, consistent with acceleration at the start
of each move. Least squares through zero at 0.25 power gives **138.17**; the
single 0.50 point gives **150.67**. Battery, robot load and repetitions were not
recorded. Code: `PollenDriveCalibration.FORWARD_MAT_COEFFICIENT` and
`FORWARD_HALF_POWER_COEFFICIENT`.

### Shoot-mode requested moves

| Requested | Measured forward | Measured sideways | Distance | Direction |
| --- | ---: | ---: | ---: | ---: |
| 100 cm forward | 107 cm | not reported | 107 cm | 0 deg |
| 100 cm sideways | not reported | 80 cm | 80 cm | 90 deg |
| 75 cm at 45 deg | 54 cm | 31 cm | 62.3 cm | 29.86 deg |

Unknown for these three: drive power, installed code and coefficient, battery,
load, left or right strafe, repetitions and heading drift. The team marked the
settings as "different or uncertain". What they do show:

- If those runs used the 129 baseline, forward travelled about 7% farther than
  requested and sideways about 20% less.
- A 45 deg command moved at about 30 deg. The sideways part comes up short, so
  more drive time alone keeps the wrong direction.

MAT_TRIAL turns these three points into a correction for both angle and time,
assuming the old 129 model was installed and that left and right behave the
same. Code: `PollenDriveCalibration.move()`.

### What the models predict at power 0.20 (not measured)

| Request | Baseline (129) | MAT_TRIAL |
| --- | --- | --- |
| 100 cm forward | 3.876 s at 0 deg | 3.622 s at 0 deg |
| 100 cm sideways | 3.876 s at 90 deg | 4.845 s at 90 deg |
| 75 cm at +45 deg | 2.907 s at +45 deg | 3.534 s at +56.33 deg |
| A default, 2 s forward | 51.6 cm | 55.3 cm (forward fit, extrapolated below 0.25) |

## Shooter behavior

| Setting | Auto (B and C) | TeleOp | Measured? |
| --- | --- | --- | --- |
| Launcher target | 1180 ticks/s (INIT row; 1250 before `pollen-odo-v2`) | 1180 ticks/s (INIT menu) | Used in matches; exit speed not measured |
| Feed starts | B: at 96% of target or after the Spin-up row (3 s), whichever is first (since `pollen-odo-v10`; before that, after the Spin-up row only). C: after the Spin-up row, whatever the measured speed | at 96% of target or 3 s after R1, whichever is first | 3 s is team-measured; auto feeding on speed not yet run on the robot |
| Feed power | intake + agitator 0.50 | trigger, +0.50 while firing | Code |
| Feed duration | B 10 s, C 7.5 s | while R1 held | Pollen per second not measured |

### Circle shot speed by distance (TeleOp, `pollen-hive-v55`, not field-tested)

Circle aims, sets the launcher to `base + ticks-per-inch x (camera distance - base distance)` (slower
when closer than the base distance, faster when farther, kept between 900 and 1600), and feeds for 3 s (`PollenCircleShot`). Distance is the Limelight's
distance to our cell; without a view of the cell it comes from the Pinpoint and where the camera last
saw the cell (`PollenHiveAnchor`). What each default rests on:

| Row | Default | Evidence |
| --- | --- | --- |
| Circle base ticks/s | 1140 | Scored from both Beta angled spots in meet 2 (drive team) |
| Circle base distance in | 40 | Beta spots are 39.0 in from the launcher to the aim point (field geometry); 2026-11-19 Calibration Hive Aim runs: camera 0.5-1 in above geometry at that range, 4 tags |
| Circle ticks/s per in farther | 8 | **Guess** between ~14 (drag-free shot, speed ~ square root of distance) and ~4 (1180 scored from the wall start, camera ~50 in) |
| Launcher forward of center (code) | 7 in | **Estimate**; only used for the odometry fallback |

Camera distance vs. odometry geometry in the 2026-11-19 calibration runs (110 Circle aims started at the
primary start): with 4 tags of the intended cell the camera read 0.5-5.7 in more than geometry (more at
longer range); rows reading 18-30 in more were the other red cell (2-3 tags), not an error. TeleOp
recordings have no ball counts, so no log so far says which speed scores from which distance.

**Calibrating the slope** (a practice field, full battery, PollenBot TeleOp, default rows):

1. From the Beta primary spot (about 40 in on the **Circle shot** line), tap Circle 3 times with 4 balls.
   If shots are long or short there, change **Circle base ticks/s** by 20 and repeat.
2. Back up to about 55 in and repeat. Long: lower **Circle ticks/s per in farther** by 2. Short: raise it.
3. Check at about 70 in, and close in at about 30 in (the same slope takes speed off there; if close
   shots go long or short while 40 in is right, the slope differs on the two sides: tell a programmer). Record each run: distance shown, source (camera/odometry), speed, balls scored.
4. Give the programmers the final rows; they become the defaults in `PollenConfig.CIRCLE_*`.

Since `pollen-hive-v56` the recording does the bookkeeping: the driver marks balls scored after
each shot (D-pad RIGHT per ball, LEFT = miss or one fewer), and after the download
`python3 tools/shot-chart.py SESSION --out OUT` prints scored per shot by 5 in distance band and
draws distance against flywheel speed with the Circle line. Mark R1 shots too: they show what the
fixed 1160 does at each distance.

### Controller light (TeleOp, `pollen-hive-v56`, not field-tested)

Gamepad 1's light bar (`PollenShotLight`): GREEN when the camera sees our cell, the cell is not DOWN
(the strict calibration DOWN band) and the camera distance is in the INIT rows' green range (38-52 in:
around the two distances seen to score, ~40 in at 1140 from the Beta angled spots and ~50 in at 1180
from the wall start); YELLOW when the camera sees it outside that range or only the odometry anchor
knows it; RED when the cell reads DOWN or the hive has not been seen this run. A colour must hold
0.25 s before the light changes (the camera sees the tags in only part of its frames). Only
PS4/PS5-style controllers have the light; others ignore it. Set the range from the shot chart.

### Launcher gains (PIDF) and battery correction (`pollen-hive-v56`)

Every launcher OpMode now reads its gains from `PollenLauncherPidf` (P 40, I 0, D 0, F 12.5: the
StarterBot gains every measured spin-up and speed in this file was taken with). TeleOp and
Calibration Launcher have INIT rows for P (steps of 5), F (steps of 0.5) and **F follows battery**
(OFF by default): F x 12.5 V / battery, at most x1.35 either way, re-sent to the hub at most once a
second and only when it moves 2%. The autos always use the shared numbers. For reference only, the
older `lox/` launcher (a different robot) was tuned to P 265, F 14.098 with a flywheel tuner.

What the logs show so far (`docs/research/cycle-time.md`): the wheel drops to 81-92% of target per
volley and the battery reads about 10 V while feeding. Whether a different P or F scores more balls
is unknown. **Tuning in Calibration Launcher** (full battery, same 4 balls each time, watch the
**Launcher watch** line and the `PollenLauncher VOLLEY` robot-log lines):

1. Default rows, 3 volleys: note spin-up seconds, dips, lowest %, and back-to-speed seconds.
2. F: if spin-up overshoots (measured stays above target) lower F by 0.5; if it settles below target,
   raise it. F alone should hold the target within a few percent with no balls.
3. P: raise by 10 at a time while back-to-speed gets shorter and the wheel does not oscillate
   (measured swinging above and below target after a ball). Stop at the first sign of oscillation.
4. Repeat 1 with a tired battery (about 12.0 V at rest), with "F follows battery" OFF then ON.
5. Give the programmers the rows; they become `PollenLauncherPidf.P/F`. Count balls scored before
   changing a match default.

### First ball falls out: agitator back-off (`pollen-hive-v56`, OFF, not field-tested)

Drive team (meet 3 ideas): the first ball of a volley often falls out instead of flying. A possible
cause, **not confirmed**: between shots the right trigger runs the agitator (half the trigger), which
can leave a ball pressed against the stopped flywheel; the flywheel then rolls it out while spinning
up. The INIT row **Agitator back-off at spin-up** (0 s = off, up to 0.5 s) runs the agitator
backwards at 0.5 power for that long at every new spin-up (R1 pressed, or a Circle shot) and holds
feeding until it ends (`PollenAgitatorBackOff`). First check with slow-motion video of trigger intake
then R1: is the first ball already touching the wheel? If so, try 0.15-0.25 s and compare.

### Feeder stall, October 24

The launcher spun in auto and TeleOp but the feeder never ran. Both used to wait
for the encoder to read at least 1200 ticks/s (96% of target); TeleOp's check
came from the original StarterBot code. The likeliest cause is the measured
speed no longer reaching 1200: a loose launcher encoder cable, a low battery, or
a raised TeleOp INIT speed. Build `pollen-mat-v5` feeds on fixed times instead,
and TeleOp telemetry flags a measured speed near 0. Check "Launcher target /
measured" on the next run and record what it shows.

On `pollen-mat-v5` the launcher and intake ran but the agitator still did not.
The agitator replaced a windmill servo that ran at full power while shooting
(PR #15 commented out `agitator.setPower(1)`), and since then it had only
received the intake's 0.5 command. Build `pollen-mat-v6` runs the agitator at its
own feed power, default 1.0, in auto and TeleOp, and shows "Intake / agitator
command" on the screen. If that line reads 1.00 and the agitator still does not
turn, check its wiring, port and configuration name (`agitator`).

Because the agitator, not the speed check, was still failing after v5, build
`pollen-mat-v8` brings the speed check back in TeleOp only, as an early start:
feeding begins at 96% of target speed or after 3 s, whichever is first, and the
screen says which. If it says "up to speed" on every shot, the encoder reads
correctly. If it always says "spin-up timer", the launcher never reached 1200
ticks/s, which may be why the original strict check failed.

Not measured yet: actual speed reached in 3 s, pollen launched per second, shot
spread, and whether 4 pre-loads tip the hive from either start. The field's own
calibration (3 nectar + 2 pollen holds, one more tossed pollen tips) is a field
check, not a launch count.

## Margins that set the accuracy we need

| Route | What must be true | Nominal margin |
| --- | --- | --- |
| B Square and C parking | end partly on the tape and off the side wall | about 14 cm each way, roughly 12% of the 110-117 cm lateral travel |
| C start | 18 in robot between the flower and the midline | 2.6 cm per side (5.2 cm total slack) |
| B Square leg 3 | clear the side-wall flower | 21.6 cm |
| C leg 1 | pass the flower going forward | 2.6 cm |
| C timing | finish before the 27 s hard stop | planned 25.4 s; 0.6 s under the editor's 26 s limit |

A route is usable once repeated runs land well inside these margins with the
real load and battery.

## Highest-value next measurements

Odometry and Pedro Pathing will replace timed driving, so MAT_TRIAL is frozen:
run the current routes to confirm they are safe to use until then, but do not
spend field time refining the drive model.

1. **Launcher**: TeleOp's "Feed" line on each shot ("up to speed" or "spin-up
   timer"), measured speed after the 3 s spin-up, then pollen per 10 s feed,
   from B's start and C's start. This carries over to every future autonomous.
2. **B Square and C, full routes as installed**: does the robot end partly in
   the loading zone and off the wall, without touching the hive frame or a
   flower? Record the endpoint and heading.
3. **Cycle timing**, once the mechanisms exist: seconds to shoot a full load,
   seconds to collect one, and driving time between the shooting spot, the
   flower and the parking zone. See
   [what carries over](POLLEN_AUTONOMOUS_EXPLAINED.md#what-carries-over-to-odometry-and-pedro).
4. **Footprint and C placement**: real width and length including intake and
   bumpers, the height of the part that touches the wall, and whether the real
   robot fits between the event field's flower and the midline with C's
   2.6 cm-per-side nominal gaps.
5. **Loop rate**: note any `LOOP STALL WHILE DRIVING` stop. The code now stops
   on a pause over 0.25 s while driving, so a stall shows up instead of
   silently moving the robot off its route.

Record one row per run:

| Date | Build | Mode / leg | Profile | Power | Requested cm / deg | Seconds | Forward cm | Sideways cm | Heading change deg | Battery V | Load | Notes |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| | | | | | | | | | | | | |

If a route misses, adjust that leg's distance or angle in the INIT menu and
record the new setting here; do not refit `PollenDriveCalibration.java`.
