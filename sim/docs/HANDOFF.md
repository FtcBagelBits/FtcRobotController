# How Bob Lab 1.5 works

Start with the [driver guide](../README.md). The simulator runs on a laptop and talks only to the browser on loopback. It compiles the hardware-independent parts of TeamCode from the current checkout. It has no Control Hub connection.

## Follow one button press

```text
Keyboard or gamepad → Input → World.step every 20 ms
                                  │
                     Vision → delayed tag observations
                                  ↓
                  R uses PollenPractice, A–D use Brain
                                  ↓
                PollenFacing.mix → Drive → Field contacts
                                  ↓
                  Feed → free flight → Shot.judge
                                  ↓
                   Report → display, replay and CSV
```

1. The browser queues one input per tick, up to eight per request. During a slow display frame, multiple ticks can share the last observed stick position. A banner reports discarded time. The server validates all samples before stepping. Without a request, simulated time stands still.
2. **Vision** samples tag centers every third tick. A frame carries its capture time and estimated pose. The delay rounds up to a tick. Mount settings, cells and height tests come from TeamCode. Visibility, lens position, noise and frame rate are approximations. The moving turret experiments widen the sideways detection gate. There is no image decoding.
3. **PollenPractice** follows the order of PollenBot.loop(). It calls PollenHiveAim, PollenDriverPose, PollenCircleShot, PollenManualLauncher, the shared feed rule and the drainer and intake tuning. It uses encoder ticks per second for the flywheel. Pressing Circle once can start a full sequence. In the lab, **Brain** instead seeks a descending crossing and leads by the remaining feed time plus flight time. A uses simplified chassis aiming. B–D test hypothetical turrets.
4. **Drive** advances the chassis in four 5 ms steps. Wheel powers set robot-relative forward, strafe and turn targets scaled by voltage. The translation limit applies to the whole velocity change. Releasing the sticks uses a separate braking response. Seeded encoder scale errors and gyro drift affect the estimated pose.
5. **World** runs one tick from top to bottom in step(). It releases the ball after chassis motion. Its first recorded frame has zero elapsed flight time. **Shot** solves the descending crossing of the opening plane under constant gravity. When the ball cannot reach it, review ends at the apex. Arrivals are sorted by exact time and reported on the next available frame. A recorded flight can end before its verdict.
6. **Report** gives every value in a recorded tick a name in frameFields(). The browser files read the same names, such as `s.hive.inside`. It also saves commands in a UTF-8 tape. The first line identifies simulator and TeamCode builds, the second holds [profile settings](../README.md#repeatable-experiments), then each tick has forward, right, turn, button bits and signed trigger. See [Input.java](../src/bob/Input.java). A tape needs its matching engine. Rebuild after any source change and keep private tapes outside Git.

## Geometry and conventions

In the overhead view, field x goes right and y goes toward the audience. Heading zero points up, positive clockwise. The team's route axes are forward and left, with positive turns counterclockwise. The primary red start has x −10 in and y 61.585 in. Blue rotates the start, heading, active face and route by 180°. The primary clusters are 34 and 42 respectively.

- [PollenFieldGeometry](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pollen/PollenFieldGeometry.java) supplies walls, half-width, gap, hive center, opening depth and launcher alignment. The two alliances mirror the nominal red dimensions. In R the outlet uses the TeamCode launcher transform. Its estimated offsets are 7 in forward and 2.74 in left. A–D keep a centered outlet.
- The loading zones and gardens come from [the field layout](../../docs/POLLEN_FIELD_LAYOUT.md#zones). Field.parked needs a chassis corner inside our loading zone, so a robot that only overlaps a corner of the tape reads No.
- The robot code has no ball counter and does not stop a fifth ball. The model leaves the ball on the floor and adds one to **Fifth-ball risks** for each new ball met with four aboard.
- The **Primary AUTO** overlay connects the default start, shot spot and park nodes returned by [PollenHiveRoute](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pollen/PollenHiveRoute.java). It omits collection detours, timing and recovery. Actual AUTO checks use a conservative combined hive envelope and a midline constraint. Use the team's route checks for AUTO planning.
- [Field.java](../src/bob/Field.java) uses [the field layout](../../docs/POLLEN_FIELD_LAYOUT.md) for floor contacts. The rotated 18-inch chassis bounding box slides against both foot bars, four flower envelopes and the perimeter. A short robot can fit below the suspended cells. The practice drill allows crossing the midline. The V4 outline is an independent visual check. At the flush start the slightly larger mesh can extend about 0.01 in past the nominal wall.
- Suggested shifts preserve the realized ball velocity, scatter, time and chassis heading. The translated chassis must clear obstacles at release. A suggestion gives no guarantee about the path to get there. Flight ignores rim and frame impacts, drag, spin and bounce. The drill omits other robots, referee logic and full match phases.

## Evidence and estimates

The December 12, 2026 laptop analysis used 26 distinct TeleOp CSVs. These are earlier robot recordings. We estimated parameters from the first 20 files by filename and held out the last six for a separate check. Repeat downloads count once. The [read-only analysis](../calibrate.py) prints aggregates and pipes temporary numeric samples directly to Java. It never updates defaults.

| Quantity | Basis in 1.5 |
|---|---|
| Forward and turn at 12 V | Sustained-command medians of 57.89 in/s and 248.62°/s. Held-out medians were 58.60 and 247.45. |
| Drive response | Estimated from short training windows using position and heading error. Drive, brake and yaw time constants are 0.19, 0.04 and 0.14 s. Strafe stays an estimate at 42 in/s. Only 15 isolated training samples met the strafe filter. |
| Spin-up | Median 1.103 s from rest to 96% across 50 training spin-ups. Held-out median 1.078 s across 35. R assumes no separate per-ball dip. |
| Ball exit | Estimated 212 in/s at 1040 ticks/s, proportional to wheel speed. Assumed 12 in height and 69° elevation. R uses TeamCode's speed law. First release takes 140 ms and subsequent releases default to 650 ms rounded to 660 ms. |
| Scoring and scatter | Estimated clear window 16.8 × 11 in at 55 in. Baseline standard deviations of 0.85° elevation, 1.7° yaw and 2.3% speed. A delivery means a modeled entry. |
| Pickup and tipping | Estimated front strip 5–11 in ahead and ±8 in wide. Baseline 82% pickup at full power, 280 ms retry and four-ball limit. Nominal tipping counts of three then eight, with a 1.3 s transition and schematic redistribution. |

For validation, replay recorded wheel powers and battery readings, starting near rest at the measured pose. Drop intervals across invalid odometry or gaps over 160 ms. Disable wall contacts because the absolute field position is unknown. The comparison is against recorded odometry. Windows can overlap and counts are observations, not independent trials.

| Horizon | Windows | Position RMS | Heading RMS |
|---|---:|---:|---:|
| 1 s | 314 | 4.79 in | 10.09° |
| 3 s | 203 | 13.69 in | 20.15° |
| 10 s | 26 | 46.01 in | 88.79° |

Use these results to judge short practice motions. The ten-second errors are too large for field placement. Measure release geometry and speed, ball timing, dispersion, braking, pickup, camera latency and odometry drift before drawing mechanical conclusions.

## Verification

From the checkout root with a JDK on PATH, run the checks below. The three browser scripts use Python Playwright and Chromium. Set CHROMIUM for a custom executable. CAD checks require the private V4 installation.

```sh
bash sim/run.sh test
node sim/tests/teleop.cjs
python3 sim/tests/browser.py
python3 sim/tests/driver.py
python3 sim/tests/cad.py
python3 sim/experiments.py
python3 sim/calibrate.py "$HOME/Desktop" --day 20261212 --validate
```

The final command requires local downloads under hive-session-*/pollen-hive/teleop. The experiments run 13 conditions with 30 matched seeds and four lab profiles, writing only to sim/build/sensitivity. Confidence intervals cover variation across simulator seeds. Scores from prior engines are obsolete.

Use the team computer tests and Gradle checks in [AGENTS.md](../../AGENTS.md) for integration. Keep CAD, ZIPs, test media, raw data and builds out of Git. The installer verifies a single mesh outside the checkout. LocalModel checks it again before serving it through an authenticated session. Test screenshots and browser control settings live in temporary directories. Quit the server when finished.
