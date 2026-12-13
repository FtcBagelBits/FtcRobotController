# Primary Shooter - Angled Left

**We shoot first.** Driver Hub:
Autonomous list, group **1 Match**. Same start, garden trip and park slot as Emergency Primary Shooter + Garden. The difference: both volleys are shot from a
spot off the wall and to the left (toward the garden), turned to aim at our cell.

## What the robot does

<div class="side" markdown="1">
<div markdown="1">

![Route: start, one leg to the shot spot, aim at our cell, garden and back to the spot, park in the INNER slot](img/primary-angled-route.svg)

</div>
<div markdown="1">

Estimates only. Recheck on the rebuilt robot.

| Time | What happens |
| --- | --- |
| 0 - 1.2 s | One straight leg to the spot: 8 in off the wall, 10.5 in left. Launcher spins up on the way. |
| 1.2 - 2 s | Turns in place to the **calculated** aim, about 12.7 deg right (it points the launcher, which is left of the robot's center). |
| 2 - 5 s | Shoots its 4 pollen. Does not wait for the camera. |
| 5 - 13 s | Clears leftovers while turning. The intake waits until clear-out ends, then collects at the garden. |
| 13 - 19 s | Backs out, **turns around** again (turret to the hive), back to the same spot; turns to the same aim. |
| then | Shoots again **only if** the camera sees our cell UP. |
| Park INNER | Aim to stop by **29 s working / 27 s idle**. Allow at least 4.1 s from the spot. |

**Odometry aims the robot.** The camera checks for UP on the return. If time runs short,
park with the load for TeleOp. **Four balls maximum.** Shoot before collecting again.

</div>
</div>

## Before the match

**1. Agree with the partner.** We shoot first. They park OUTER and stay out of
the garden lane. Our robot also uses the space 8 in off the wall in front of the start.

**2. Put the robot on the field**.

<div class="side" markdown="1">
<div markdown="1">

![Placement: back flat on the wall, front (turret) to the hive, robot edge 1 in from the center seam so the launcher is on the hive center](img/shoot-and-park-placement.svg)

</div>
<div markdown="1">

- **Red:** at the **audience** wall. **Blue:** at the **scoring-end** wall.
- **Back flat on the wall**, **front** (turret with the camera, and the intake) **to the hive**.
- **1 in (2.5 cm) from the center seam** puts the launcher on the hive centerline. INIT row 2 says 1.00. The aim is calculated from this spot, so
  measure the gap before INIT.
- Exactly **4 pollen**. **Fresh battery.**

</div>
</div>

**3.** Pick **Primary Shooter - Angled Left** (group 1 Match). **4. INIT, then hands off.** **5. Row 1:** **LEFT red / RIGHT blue**.

<div class="page-break"></div>

## Primary • Check INIT before START

| Line | Should say |
| --- | --- |
| Status | `READY`. Physically check the forward zip tie. There is no turret status line. |
| Row 1 Alliance | `RED audience-side cell (tags 34-37)` or `BLUE scoring-side cell (tags 42-45)` |
| Row 2 Start gap to center seam in | `1` (matches where the robot really is) |
| BUILD / RUN | `pollen-hive-v75` / `MATCH / LIVE` |
| Plan | `PRIMARY ANGLED: drive to 8.0 in away / 10.5 in left, turn -12.7 deg, ...` |
| SETTINGS | `all defaults` (or only the change the coach asked for) |
| Odometry | `READY` |

**Press START** at the signal.

## Options (INIT rows, in screen order)

D-pad up/down = row, left/right = change, LB/RB = jump 5. **Triangle** = this row to default. **Circle** = all
route rows to default (keeps alliance and camera). **Square = save on the Hub for every later INIT** (its own
saved file, separate from Emergency Primary). No Execution row: it always runs LIVE.

| Row | Setting (default) | What it does |
| --- | --- | --- |
| 1 | Alliance (choose) | Which cell the camera watches. Every INIT. |
| 2 | **Start gap to center seam in** (1.00) | Where the robot starts: its edge this far from the center seam. The aim and the garden and park points use it. |
| 3 | Start delay s (0) | Waits before anything. |
| 4 | Launcher ticks/s (1060) | Flywheel speed, steps of 20. |
| 5, 6 | Launcher P / F (150 / 14.5) | Wheel speed control. Leave both at defaults unless testing. |
| 7 | Match travel and park power (1.00) | Driving speed. |
| 8, 9 | Beta first / second agitator feed s (3, 3) | Length of each volley. |
| 10 | Beta garden total inward passes (1) | 2 = push into the garden again, about 2 s more. |
| 11 | Park by (working) s (29) | Target stop time from START while collecting, feeding or clearing. |
| 12 | Clear-out s after volley (3) | Launcher + agitator keep running to empty the robot. 0 = off. |
| 13 | **Angled shot spot left in** (10.5) | Where to shoot from: inches left of the start (toward the garden). Negative = right. |
| 14 | **Angled shot spot away from wall in** (8) | Where to shoot from: inches off the end wall (3 to 24). |
| 15 | **Aim target in left of center** (+2.0) | Where on the cell to aim, inches left of its middle; +2 = 2 in left. 0.5 in steps. |
| 16 | Park by (idle) s (27) | Earlier target when waiting. Limited to the working target. |
| 17 | Park drive estimate s (4.1) | Time from shot spot to stopped. Recheck on this robot. |

**Plan check.** Rows 2 and 13–15 set the aim. Confirm the gap and turn sign. The camera needs over 1 s of confirmed UP after settling for the return volley. The first shot skips that check.

## If a check fails

- **CHOOSE ALLIANCE** — select the color now. A missed choice lets the camera pick a cell and leaves the old TeleOp alliance. **FIX THIS** — correct the settings. START can substitute defaults.
- **Odometry** — hold still through re-zero. If it stays faulty, use the coach’s timed fallback.
- **No camera** — expect the first shot only. If the angled path is unreliable, use **Emergency Primary Shooter + Garden** (sheet 6) or **Emergency Odo Shoot + Park** (sheet 1).

**Watch the load.** The 3 s clear-out can overlap the turn. A blocked intake or agitator can briefly reverse both. Parking can cut a volley short. Call the count before TeleOp. Treat an unknown load as full.
