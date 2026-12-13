# Recordings and Control Hub storage

**Student rebuild, v88.** After STOP, open `shot-summary.md` in the download.
For a single Circle attempt, use `shots/circle-attempts.csv`. To replay a saved day
on the laptop, run `python3 tools/shot-chart.py runs/2026-12-03 --out /tmp/pollen-shots`.
The standalone report is `summary.md` inside the output directory.

| What to check | Evidence |
| --- | --- |
| Did aim refuse to start? | AIM_REFUSED has a reason and no new shot number |
| How long until feed? | SHOT_START, SHOT_SPEED and SHOT_FEED give timestamps in seconds from START. Check `by` for speed or timer |
| Why did it end? | SHOT_DONE finished the command. SHOT_CANCEL gives the phase and reason. A new start can replace the previous attempt. A cut-off recording can leave the ending unknown |
| How many scored? | Look for the last SHOT_RESULT from the driver. Blank means unknown, zero means a marked miss |

`circle_n` counts Circle starts. `volley_n` counts all feed starts, including R1.
The reader pairs SHOT_FEED with the following Circle SHOT in event order. It
never assumes the numbers match. Older logs can lack the second number. Aim-only
trials with feed disabled have no distance shot to count. A feed command or
velocity dip alone cannot confirm that pollen left the robot.

**Position checks.** Start with `teleop-summary.md` from the stopped download.
The Pinpoint gaps section groups consecutive unavailable readings. It shows the
first reported problem and the next READY sample, or the end of the recorded data.
These times are observations. Missing samples can hide brief interruptions.

In TeleOp look for ODOMETRY events with PINPOINT lost
and PINPOINT back. Coordinates stay unknown during a gap. Driver steering remains
available. A new camera sighting is needed before the remembered target works again.

The [short runs](REBUILD_CALIBRATION.md) add odometry,
drainer and launcher CSVs to the existing traces budget and labeled camera results to reports.
The download includes calibration-summary.md alongside auto-summary.md, inside
the ZIP too. These traces stay with the raw session. The older recording reference
below includes modes retired on this branch.

Build **pollen-hive-v75**. What the robot writes down in each mode, where it goes, how much room
it may use, how to get it off the Control Hub, and how to turn a move rehearsed in TeleOp into
draft autonomous waypoints.

Status: the code and tools below pass the computer tests. **Nothing here has run on the robot
yet** (written in a cloud session, 2026-11-16). The first-run checks are at the end.

## What is recorded

| Mode | Robot log (`PollenAuto` / `PollenHive` / `PollenTeleOp` lines) | Its own file under `/sdcard/FIRST/pollen-hive` |
| --- | --- | --- |
| **Calibration Garden Pickup / Flower Drain** | Driver Hub shows phase, elapsed seconds and pose relative to START. | `auto/auto-DATE-TIME.csv` records overrides, phase changes, pose about every 0.1 s, contact limits, final state and fault details. See [collection practice](POLLEN_COLLECTION_PRACTICE.md). |
| **PollenBot TeleOp** | START line with every setting; STOP line | `teleop/teleop-DATE-TIME.csv`: 20 rows a second while anything is happening (1 a second when idle): sticks, triggers, R1/L1, power to all four wheels, intake and agitator power, launcher target and measured speed, launching/feeding/reversing, Pinpoint position, battery, slowest loop, and (v56) intake, agitator and launcher current. Since v39 no rehearsal marks (L1 is the unjam button; the L1 column records it). Event rows: AIM, SHOT, LAUNCHER, DRAINER, LIGHT (below). |
| **Odo Shoot + Park, Odo Supporting Shooter, Angled, Emergency Timed Shoot/Support** | Route during INIT, every setting at START, phases, warnings, result, 4 samples a second | `auto/auto-DATE-TIME.csv`: the same lines, with the Hub's clock. New in v10. |
| **Hive autos and Calibration shot and garden modes** | START, transitions, camera frames while shooting | `reports/*.txt` (settings, motor map, decisions) and `traces/*.csv` (10 rows a second: decisions, motors, encoders, camera tags, battery). v10 adds every camera value, the trace name, install time and storage to the report. |
| **Calibration Hive Camera (No Motors)** | CHECK lines | `reports/camera-*.txt` |
| **Calibration Hive Pipeline Benchmark** | none | `benchmark/hive-*.jsonl` (large) |
| **Calibration Launcher** | v56: START line with the P/F gains and back-off; `PollenLauncher VOLLEY` line per volley (spin-up, dips, lowest speed, recovery); `PIDF` line each time the gains are sent | nothing |
| **Emergency Odo Park, Emergency Timed Park, Calibration Odometry** | **nothing** | **nothing** (not changed by this build) |

Every START line now also has `installed=` (when the app was last installed, by the Hub's
clock), so two installs with the same Build label can be told apart, and `storage=[...]`.

TeleOp does **not** record: gamepad 2, drive-motor encoders or currents, the camera, or any
mechanism that is not in `BioBuzzStarterbotOpMode` yet (the flower drainer servo, when it is
merged, needs a column added in `PollenTeleOpRecorder`).

### TeleOp shots, launcher and light rows (v56)

Columns `intake_amps`, `agitator_amps`, `launcher_amps` (added at the end; tools read columns by
name): each reading is a message to the hub, so the TeleOp reads ONE motor every 0.05 s in turn
(each motor about 6-7 times a second; NaN until first read). For jam detection later (intake and
agitator) and launcher tuning; nothing acts on them yet.

Event rows (`kind` column; the text is in `note`, under 200 characters so `runs/` keeps it whole):

| kind | note | When |
| --- | --- | --- |
| `SHOT` | `SHOT n= how=r1/circle distance_in= source=camera/odometry/none target_tps= x_in= y_in= heading_deg= battery_v=` | Feeding starts (R1 or Circle). |
| `SHOT` | `SHOT_END n= feed_s= dips= min_pct=` | Feeding stops. `dips` is the launcher's estimate of balls launched. |
| `SHOT` | `SHOT_RESULT n= scored= how= distance_in= source= target_tps= dips=` | Each D-pad RIGHT (+1) or LEFT (-1) tap after START; the last one per shot counts. |
| `DRAINER` | Button, command, command change and servo current summary after a move | Match to video. Current is shared by all Control Hub servo ports. There is no arm angle sensor. |
| `LAUNCHER` | `VOLLEY n= target_tps= spinup_s= feed_s= dips= min_pct= worst_recover_s= unrecovered= last_dip_s=` | Each volley ends (`PollenLauncherWatch`). |
| `DRAINER` | Button, command, command change and servo current summary after a move | Match to video. Current is shared by all Control Hub servo ports. There is no arm angle sensor. |
| `LAUNCHER` | `PIDF p= f= battery_v=` | Only with "Launcher F follows battery" ON, when F is re-sent. |
| `LIGHT` | `LIGHT color= why=` | The controller light changes colour. |

`python3 tools/shot-chart.py FOLDER_OR_ZIP_OR_runs/ --out OUT` turns the SHOT rows into balls
scored per shot by distance band, `shots.csv` and `shot-chart.svg` (distance vs flywheel speed,
with the Circle speed line). `ftc.sh logs` runs it into `shot-summary.md` and `shots/`.

## Where it lives and how big it can get

| Folder | One run may write | Folder budget | When the budget is used up |
| --- | ---: | ---: | --- |
| `teleop/` | 8 MiB (about 24 min of nonstop driving) | 128 MiB (about 6 h) | New TeleOp runs are not recorded; the robot drives normally |
| `auto/` | 1 MiB (a 30 s auto is about 20 kB) | 32 MiB | Odo and Timed shooter fallback logs remain in the robot log |
| `traces/` | 2 MiB | 64 MiB | Hive autos run without a trace |
| `reports/` | a few kB | none | |
| `benchmark/` | 500 MiB | none | v10: a benchmark refuses to start with less than about 600 MB free |

- **Nothing on the robot ever deletes a recording.** A full budget stops new recordings of that
  kind and says so on the INIT screen; it never stops the robot.
- No recording starts unless 32 MiB plus the run limit would still be free.
- The largest the three budgeted folders can reach together is 224 MiB. The benchmark folder is
  the one that can fill a Hub: each full run is 0.1-0.2 GB.
- The SDK's own logs limit themselves: `robotControllerLog.txt` rotates at 4 MB and keeps 4 older
  copies (about 20 MB), and only the last 9 match logs are kept (SDK source: `RobotLog.java`,
  `AppUtil.MAX_MATCH_LOGS_TO_KEEP`). That is also why they are not a safe long-term record: a
  busy hive session can push an earlier run out of the robot log.
- Sizes measured in a computer simulation: 289 bytes per TeleOp row, about 130 bytes per auto line.

## How much room is left

1. **On the Driver Hub, every INIT** of TeleOp, the match autos and the hive autos shows
   `Hub storage: 5.21 GB free | teleop 20/128 MB, auto 1/32 MB, traces 12/64 MB, ...`.
   A `STORAGE WARNING` line appears when a folder is 80% full, when a budget is used up
   (`NOT RECORDING`), or when less than 500 MB is free.
2. **From the laptop:** `bash tools/ftc.sh storage` (read-only).
3. **In every download:** `storage.txt`.

REV lists the Control Hub's storage as 8 GB; some units have 16 GB. What matters is the free
number above: it has not been read from this robot yet.

## The lifecycle

1. **Record.** Each run opens its own file at START and closes it at STOP.
2. **Download** after each block of practice and after every event, with the OpMode stopped:
   `bash tools/ftc.sh logs "$HOME/Desktop/session-$(date +%Y%m%d-%H%M%S)"`.
   The ZIP holds everything: recordings, reports, settings, SDK logs, `teleop-summary.md`,
   `auto-summary.md` and a `rehearsals/` folder.
3. **Keep the ZIP** (laptop and the team Drive). After step 5 it is the only copy.
4. **Check:** `bash tools/ftc.sh storage`.
5. **Prune when a warning shows**, or before an event:
   `bash tools/ftc.sh prune "$HOME/Desktop/session-..."` lists what would go;
   add `--delete` to do it. It removes from the Hub only recordings whose checksum equals the
   downloaded copy. Saved settings (`*.properties`), configurations and SDK logs are never
   touched. A file that changed since the download, or was never downloaded, stays.

Every download pulls every recording still on the Hub, so downloads get slower until a prune.

## Rehearse a move in TeleOp, then make it autonomous

For moves that are easier to find by driving than by measuring: collecting from the garden,
lining up on the flower, a parking path.

TeleOp **AIM rows** (v36): every Circle aim writes `AIM_START` (camera bearing, the cell, the
odometry estimate when known, the heading), `AIM_AGAIN` for each extra turn after a camera check,
and `AIM_DONE` (degrees turned, seconds, turns, the camera's remaining error) or `AIM_CANCEL` /
`AIM_REFUSED`, in the `note` column with kind `AIM`. **Calibration Hive Aim** writes the same rows
with both the camera and the odometry estimate, to compare them.

**v39 (match 2): PollenBot no longer has the L1 / Triangle rehearsal marks** (L1 is now unjam). The
steps below apply to recordings from v36-v38, or to a practice mode that turns the marks back on
(`PollenTeleOpRecorder.loop` still supports them).

1. Put the robot where the autonomous would begin the move, facing the way it would face. For a
   move after the first volley that is the start spot S: back flat on the end wall, launcher to
   the hive. **Keep it still through TeleOp INIT** (the Pinpoint calibrates then). INIT must show
   `Recorded position: Pinpoint READY`.
2. START. Press **L1** (Circle before v36): one buzz, and the screen shows `REHEARSAL 1`.
3. Drive the move the way the robot should do it: smoothly, **without turning** (today's routes
   hold one heading), intake on the triggers where the auto should collect. Stopping for a
   moment is fine: a pause becomes a hold.
4. Press **Triangle**: two buzzes. To try again, put the robot back and press L1: that is
   rehearsal 2. Note which ones were good.
5. STOP, then download. `teleop-summary.md` lists each rehearsal: its timeline, a waypoint table
   in cm from the L1 spot (forward = toward the hive, left = left looking at the hive), each
   leg as `cm @ angle` like the Odo menus, and draft `move(...)` lines in the style of
   `PollenHiveRoute`. `rehearsals/*.svg` draws the driven path and the waypoints. By hand:
   `python3 tools/teleop-rehearsal.py FOLDER --out FOLDER/rehearsals`
   (`--tolerance-in 2` gives fewer waypoints; `--absolute` measures from the INIT pose).
6. Put the numbers into a route (hive INIT rows or `PollenHiveRoute`), then test in **DRIVE**
   with an empty robot before **LIVE**.

What the tool does not do: it copies where the driver went, not how fast. Autonomous uses its own
power and ramps, so read the planned time on INIT. It does not check walls or the flower; the
hive route's own footprint check still does. A turn of more than 5 degrees is flagged, not
converted.

## First checks on the robot

1. INIT PollenBot: Build `pollen-hive-v75`, a `Hub storage` line with a believable free number,
   `Recorded position: Pinpoint READY`.
2. Drive 30 s, mark one rehearsal, STOP. Loop time: compare `Slowest loop` in
   `teleop-summary.md` with what the drivers feel; TeleOp now reads the Pinpoint every loop and
   the battery once a second.
3. Run one Odo auto. The download should hold one `auto/*.csv` whose rows match the `PollenAuto`
   lines in `robotControllerLog.txt`.
4. `bash tools/ftc.sh storage`, then `bash tools/ftc.sh prune FOLDER` without `--delete`: the
   list should name every downloaded recording. This is the first proof that the Hub's shell
   has `md5sum`, `find` and `du` as the tool expects. Only then use `--delete`.
5. Check the date in a file name against the real time. The file names and `wall_ms` use the
   Hub's clock, which the SDK only corrects when it is wildly wrong.

Evidence and open options: [research note](research/logging-and-rehearsal.md). What to keep in Git
from downloaded runs: [run history](RUN_HISTORY.md).
