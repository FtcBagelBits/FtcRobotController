# Emergency Primary Shooter + Garden

**Emergency only.** The match auto when we shoot first is now **Primary Shooter - Angled Left**.
Use this straight wall shot only if the coach says so. Driver Hub: Autonomous list, group **3 Emergency**.

The robot shoots its 4 pollen, drives to the garden corner to pick up more, comes back to the same
spot, shoots again if our cell is UP, then parks in the **INNER** slot. It knows where it is from
odometry the whole time.

## What the robot does

<div class="side" markdown="1">
<div markdown="1">

![Route: start 1 in from the center seam, out to the garden corner and back, then park in the INNER slot](img/primary-garden-route.svg)

</div>
<div markdown="1">

Recheck the entire route on the rebuilt robot.

| Phase | What happens |
| --- | --- |
| First | Shoots the four preloads from the start. No camera wait. |
| Outbound | If time allows, turns the intake to the garden and clears leftovers. |
| Pickup | Runs the roller at the garden and attempts an inward pass. |
| Return | Turns back. Shoots again only after the cell is confirmed UP. |
| Park INNER | Stop by **29 s working / 27 s idle**. Budget at least 5.46 s from the shot spot. |

Points if it all works: LEAVE 3 + PARK 5, and 20 for every tip.

</div>
</div>

## Before the match

**1. Agree with the partner.** We shoot first. They shoot the other cell after our tip, stay out of
the garden lane until we are clear, and park in the **OUTER** slot. Show them the partner sheet.

**2. Put the robot on the field** (same spot as Emergency Odo Shoot + Park).

<div class="side" markdown="1">
<div markdown="1">

![Placement: back flat on the wall, front (turret) to the hive, robot edge 1 in from the center seam so the launcher is on the hive center](img/shoot-and-park-placement.svg)

</div>
<div markdown="1">

- **Red:** at the **audience** wall. **Blue:** at the **scoring-end** wall.
- **Back flat on the wall**. The **front** (turret with the camera, and the intake) **faces the hive**.
- **1 in (2.5 cm) from the center seam**. That puts the launcher on the hive's center. INIT row 2 says 1.00; the routes follow that row.
- Exactly **4 pollen** loaded. Not touching a flower. Not in the loading zone.
- **Fresh battery.** Practice runs dropped to about 10 V during shooting.

</div>
</div>

**3. On the Driver Hub**, pick **Emergency Primary Shooter + Garden** (group 3 Emergency).

**4. Press INIT. Then hands off.** The robot zeroes its
position at INIT. If it gets moved afterwards, set it back in place and hold it still for a second: it
zeroes itself again. START also takes wherever the robot sits as its start, so **place it exactly**.

**5. Pick the alliance, every INIT.** Row 1: D-pad **LEFT = RED**, **RIGHT = BLUE**.
Without it the robot still runs and the camera picks our cell, but TeleOp Circle keeps the **old** alliance.

<div class="page-break"></div>

**6. Check the screen:**

| Line | Should say |
| --- | --- |
| Status | `READY` |
| Row 1 Alliance | `RED audience-side cell (tags 34-37)` or `BLUE scoring-side cell (tags 42-45)` |
| Row 2 Start gap to center seam in | `1` (matches where the robot really is) |
| BUILD / RUN | `pollen-hive-v75` / `MATCH / LIVE` |
| SETTINGS | `all defaults` (or only the change the coach asked for) |
| Hive cell camera sees | `Primary preload skips Hive UP` (not `NO CAMERA`) |
| Camera calibration | tilt and lens numbers (not `NOT CALIBRATED`) |
| Odometry | `READY` |

**7. Press START** when the match starts.

## Options (INIT rows, in screen order)

D-pad up/down = row, left/right = change, LB/RB = jump 5. **Triangle** = this row to default. **Circle** = all
route rows to default (keeps alliance and camera). **Square = save on the Hub for every later INIT:
only if the coach says.** There is no Execution row: every auto always runs LIVE.

| Row | Setting (default) | What it does |
| --- | --- | --- |
| 1 | Alliance (choose) | Which cell the camera watches. Every INIT. |
| 2 | Start gap to center seam in (1.00) | Where the robot starts: its edge this far from the center seam (0.25 in steps). The routes shift so the garden, the park corner and the slot stay in the same place on the field. 3.75 = the old centered-on-the-robot start. |
| 3 | Start delay s (0) | Waits before anything. Park time doesn't move, so it cuts the garden trip and 2nd shot. |
| 4 | Launcher ticks/s (1060) | Flywheel speed, steps of 20. Shots short: up. Long: down. |
| 5, 6 | Launcher P / F (150 / 14.5) | Wheel speed control. Leave both at defaults unless testing. |
| 7 | Match travel and park power (1.00) | Driving speed. Lower is gentler but may not finish. |
| 8, 9 | Beta first / second agitator feed s (3, 3) | Length of each volley. These are the Match values. |
| 10 | Beta garden total inward passes (1) | 2 = back off and push into the garden again, about 2 s more. |
| 11 | Park by (working) s (29) | Target stop time from START while collecting, feeding or clearing. |
| 12 | Clear-out s after volley (3) | Launcher + agitator keep running to empty the robot. 0 = off. |
| 13 | Park by (idle) s (27) | Earlier target when waiting. Limited to the working target. |
| 14 | Park drive estimate s (5.46) | Time from shot spot to stopped. Recheck on this robot. |

Check the turret zip tie. Count exits. A brief intake and agitator reversal can mean automatic jam clearing.

## If something is wrong

| You see | Do this |
| --- | --- |
| `CHOOSE ALLIANCE...` | Row 1: D-pad left (red) or right (blue). |
| `MOVED since INIT` | Put the robot back in place, hold it still 1 s: `zeroed again`. |
| Odometry not `READY` | STOP, INIT, robot still. Still bad: **Emergency Timed Shoot + Park**. |
| `NO CAMERA` / `NOT CALIBRATED` | Still shoots the preload and parks; no 2nd volley. Check the Limelight USB (Hub blue port). |
| `CHANGED` the coach didn't ask for | Circle. Ask a programmer before Square. |
| `FIX THIS...` or a hardware error | Programmer. Fallback: **Emergency Odo Shoot + Park** (same placement). |

**After the match:** check the video; tell a programmer the match number and anything odd. `STORAGE WARNING`
on screen: tell a mentor (the robot still runs).
