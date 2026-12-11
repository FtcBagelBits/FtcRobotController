# Turret robot baseline • v58 changes through v60

Written 2026-12-11 in a cloud session, **without the robot**. Computer tests and simulated runs pass;
nothing here has been built with Gradle, installed, or run on the robot. Every number marked GUESS
below is expected to change after the first runs.

## What changed

| Area | v57 | v58 |
| --- | --- | --- |
| Shooting end | Back (topspin launcher) | **Front**: the turret, held at a fixed forward position. The intake is on the front too |
| Auto placement | Front flat on the end wall, back to the hive | **Back flat on the end wall, front (turret) to the hive** (`PollenFacing.START_BACK_TO_HIVE = false`) |
| Turret | Only Calibration Turret | Every auto holds it forward from INIT; PollenBot and Calibration Launcher from START (`PollenTurretHold`) |
| Circle (TeleOp) | Turns the robot | Unchanged: turns the whole robot; the turret stays forward |
| Collection in the hive autos | Intake already faced the end wall | **Turns around** (180 deg) before collecting and again after, at the first spot where the turning robot clears the walls, the center seam and the field obstacles |
| Launcher defaults | Autos 1140, TeleOp R1 1160, Circle base 1140 | **1060** everywhere (weighted flywheel) |

Odo, timed and park-only autos drive the same field paths as before, now turret end first.

## Assumptions to check (most likely wrong first)

| Assumption | Where | How to check |
| --- | --- | --- |
| Turret forward = servo 0.50 with the WIDE range (500-2500 us) | `PollenConfig.TURRET_FORWARD_POSITION`, `TURRET_PWM_*` | Calibration Turret (Servo, WIDE): find the position that points straight ahead, put it in `PollenConfig` |
| The turret's shot line is 2.74 in left of the robot's center, like the old launcher | `PollenFieldGeometry.LAUNCHER_LEFT_OF_CENTER_INCHES` (also sets the 1 in primary start gap) | Measure with a tape. If the turret is centered, set the INIT row **Start gap to center seam in** to 3.75 and fix the constant |
| The turret sits 7 in forward of the robot's center | `PollenConfig.LAUNCHER_FORWARD_OF_CENTER_IN` (odometry fallback distance only) | Measure the turret pivot from the robot's center |
| Camera mount: lens 15.5 in, tilt 31.6 deg, sideways 0 | Camera INIT rows (`PollenHiveSettings.CAMERA`) | Calibration Hive Camera at the primary start; Calibration Hive Aim for the sideways correction |
| 1060 ticks/s scores from the angled spots | `LAUNCHER_TARGET_VELOCITY`, hive row **Launcher ticks/s** | Shot practice; the autos' LAUNCHER/trace rows show measured speed |
| Turnarounds at power 0.6 take about 2 s each and fit where they are placed | `PollenHiveRoute.TURN_AROUND_MIN_POWER`, `withTurn` | Robot log phases `TURN INTAKE TO WALL` / `TURN SHOOTER TO HIVE`; faults `turn timeout`, `Turn drifted out of position` |
| Pinpoint pod directions and offsets unchanged (offsets are still Lox's 156 / -81 mm) | `pedroPathing/Constants` | Calibration Odometry ([baseline test](ODOMETRY_BASELINE_TEST.md)) after the rebuild |

## What changed in v59

See [match strategy](POLLEN_MATCH_STRATEGY.md). Both turns now budget one inch for
drift. The timing check preserves partial pickups for TeleOp. The v58 simulation
results below describe the original baseline. Field validation is still needed.

## Saturday rebuild • v60

Start over with the [baseline sheet](drive-team/print/baseline.pdf). Recheck every
assumption above, including camera fit and odometry. Read back saved overrides before
changing them. Use an empty lane for the first route and four-exit checks. The new
park targets are arrival times. See [the timing model](research/meet-3-strategy.md)
for trial values. The older time estimates below predate v60.

## Quick run plan

1. Install, then on INIT of **Primary Shooter - Angled Left** check for build `pollen-hive-v60`, **Turret**
   `held FORWARD at 0.500`, Status `READY`, and **Hive cell camera sees** shows our cell. The turret
   should snap forward at INIT: keep hands clear.
2. Place it back flat on the wall, turret to the hive, 1 in from the seam. Run it once. STOP.
3. Same for **Secondary Shooter - Angled** (it waits for our cell UP: use a staged UP cell on the practice field).
4. Download after STOP: `bash tools/ftc.sh logs "$HOME/Desktop/hive-session-$(date +%Y%m%d-%H%M%S)"`.
5. In the report and trace, look for: the `TURRET` row; the first volley's measured launcher speed vs
   1060; the aim turn's end heading; each `TURN ...` phase's start and end time and any fault; whether
   the garden or flower phase made contact (`CONTACT LIMIT`); whether the return volley fired before
   the park deadline; the camera tag heights at the shot spot (for the camera calibration).

## Known gaps

- **Calibration Garden + Return** (`PollenHiveRoute.garden()`) was not changed: it still collects
  without turning around, so on this robot it drives toward the garden turret end first and will not
  pick up. The match and Beta modes use the turnaround.
- In the v58 simulation the two turnarounds cost about 4-6 s. In that version the emergency **Secondary Shooter + Flower** with a
  partner tip near 6 s now reaches its park deadline during the flower and loses its return volley; the
  match **Secondary Shooter - Angled** still fires a shortened return volley.
- The collection practice modes are placed by hand at their entry, intake toward the wall; they work
  only if placed that way.
- Beta Primary Shooter - Fast turns at the seam end of its entry lane; its entry rows leave little room
  and INIT refuses to start if a later edit leaves none.
- TeleOp driving is unchanged (robot-relative, front = turret/intake end).
