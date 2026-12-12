# Secondary Shooter - Angled

**Our match auto when our PARTNER shoots first** (the Beta mode we ran in meet 2).
Driver Hub: Autonomous list, group **1 Match**. Same start, flower trip and park slot as Emergency
Secondary Shooter + Flower. The difference: both volleys are shot from
a spot off the wall and to the right (toward the flower side), turned to aim at our cell.

## What the robot does

<div class="side" markdown="1">
<div markdown="1">

![Route: start, off the wall and right to the shot spot, aim at our cell, flower and back to the spot, park in the OUTER slot](img/secondary-angled-route.svg)

</div>
<div markdown="1">

Estimates only. Recheck on the rebuilt robot.

| Time | What happens |
| --- | --- |
| 0 - about 2 s | Straight off the wall 8 in (clear of the flower), then 10.5 in right to the spot. Launcher spins up. |
| next | Turns in place to the **calculated** aim, about 4.6 deg left (it points the launcher, which is left of the robot's center). |
| our cell UP for over 1 s | Shoots its 4 pollen (3 s). The camera only decides **when**, not where. |
| next | If time allows, turns toward the flower and clears the preloads before pickup. A very late tip skips the trip. |
| then | Returns and shoots again if time allows. Otherwise parks with pollen for TeleOp. **Four balls maximum.** |
| Park OUTER | Stop by **29 s working / 27 s idle**. Allow at least 2 s from the spot and extra time from pickup. |

**Aiming is by odometry, not the camera:** the angle comes from where the robot started, the spot and
the aim target rows. The camera is used only to wait for our cell UP before the first volley.
**If the partner never tips:** it carries four to TeleOp. With defaults it leaves the spot at about 25 s to finish by 27 s.

</div>
</div>

## Before the match

**1. Agree with the partner.** Same as the match Secondary: they shoot first and tip as early as they can,
then park INNER. Our robot also uses the space 8 in off the wall in front of the start and the flower.

**2. Put the robot on the field** (same spot as the match Secondary).

<div class="side" markdown="1">
<div markdown="1">

![Placement: back flat on the wall, front (turret) to the hive, equal 1 in gaps to the flower and the center seam](img/supporting-shooter-placement.svg)

</div>
<div markdown="1">

- **Red:** at the **scoring-end** wall. **Blue:** at the **audience** wall.
- **Back flat on the wall**, **front** (turret with the camera, and the intake) **to the hive**.
- **Equal 1 in gaps** to the flower and the center seam (spacer gauge, then take it away). The
  aim angle is calculated from this spot.
- Exactly **4 pollen**. **Drainer up**, servo plugged in. **Fresh battery.**

</div>
</div>

**3.** Pick **Secondary Shooter - Angled** (group 1 Match). **4. INIT, then hands off.** **5. Row 1:** D-pad **LEFT = RED**, **RIGHT = BLUE**.

<div class="page-break"></div>

**6. Check the screen:**

| Line | Should say |
| --- | --- |
| Status | `READY`. Check that the turret points forward. If you see `CHECK TURRET`, tell the coach before START. |
| Row 1 Alliance | `RED scoring-side cell (tags 30-33)` or `BLUE audience-side cell (tags 38-41)` |
| BUILD / RUN | `pollen-hive-v62` / `MATCH / LIVE` |
| Plan | `SECONDARY ANGLED: drive to 8.0 in away / -10.5 in left, turn 4.6 deg, ...` |
| SETTINGS | `all defaults` (or only the change the coach asked for) |
| Hive cell camera sees | Our cell's name and **DOWN** (it starts down). Not `NO CAMERA`. |
| Odometry | `READY` |

**7. Press START** when the match starts. Moving to the spot right away is correct.

## Options (INIT rows, in screen order)

D-pad up/down = row, left/right = change, LB/RB = jump 5. **Triangle** = this row to default. **Circle** = all
route rows to default (keeps alliance and camera). **Square = save on the Hub for every later INIT** (its own
saved file, separate from the match Secondary). No Execution row: it always runs LIVE.

| Row | Setting (default) | What it does |
| --- | --- | --- |
| 1 | Alliance (choose) | Which cell the camera watches. Every INIT. |
| 2 | Launcher ticks/s (1060) | Flywheel speed, steps of 20. |
| 3, 4 | Beta flower left-right / forward-back cycles (2, 1) | More gets more pollen out; about 1.4 / 1 s each. **Forward-back 0 = flower drain off:** after its shot the robot stays at its shooting spot until park time, then parks. |
| 5 | Match collection entry left cm (-34.06) | Lines the drainer up with the flower. Only with a programmer, after a miss. |
| 6 | Match travel and park power (1.00) | Driving speed. |
| 7, 8 | Beta first / second agitator feed s (3, 3) | Length of each volley. |
| 9 | Park by (working) s (29) | Target stop time from START while collecting, feeding or clearing. |
| 10 | Clear-out s after volley (3) | Launcher + agitator keep running to empty the robot. 0 = off. |
| 11 | Start delay s (0) | Not needed: it already waits for the tip. |
| 12 | **Angled shot spot left in** (-10.5) | Where to shoot from: inches left of the start; negative = right, toward the flower side. |
| 13 | **Angled shot spot away from wall in** (8) | Where to shoot from: inches off the end wall (3 to 24). Under 5 in hits the flower. |
| 14 | **Aim target in left of center** (-2.0) | Where on the cell to aim, inches left of its middle; -2 = 2 in right (the robot shoots a little left). 0.5 in steps. |
| 15 | Park by (idle) s (27) | Earlier target when waiting. Limited to the working target. |
| 16 | Park drive estimate s (2.0) | Time from shot spot to stopped. Recheck on this robot. |

The Plan line shows the turn the robot will make after any change to rows 12-14. A spot that would
cross the midline, hit the flower or the wall blocks INIT.

**Leave later rows alone** unless tuning with a programmer. Check the park targets in INIT.

## If something is wrong

Same as the match Secondary page. Fallback: **Secondary Shooter + Flower**.
