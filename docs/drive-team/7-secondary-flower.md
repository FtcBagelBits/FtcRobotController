# Emergency Secondary Shooter + Flower

**Emergency only.** The match auto when our partner shoots first is now **Secondary Shooter -
Angled**. Use this straight wall shot only if the coach says so. Driver Hub: Autonomous list, group **3 Emergency**.

The robot waits until the camera sees our cell UP (the partner's tip does that), shoots its 4 pollen,
drains the flower beside it, comes back and shoots again right away, then parks in the **OUTER** slot.

## What the robot does

<div class="side" markdown="1">
<div markdown="1">

![Route: start between the flower and the center seam, out to the flower and back, then park in the OUTER slot](img/secondary-flower-route.svg)

</div>
<div markdown="1">

Recheck the entire route on the rebuilt robot.

| Phase | What happens |
| --- | --- |
| First | Waits for UP for over 1 s. Shoots four preloads. |
| Outbound | Clears leftovers while moving toward pickup if there is time. |
| Pickup | Lowers the drainer to collect pollen from the bottom. |
| Return | Tries a second volley if time allows. No new camera check. |
| Park OUTER | Stop by **29 s working / 27 s idle**. Budget at least 3.47 s from the start and extra time from pickup. |

**If the partner never tips**, it parks with the preloads. A late tip can leave time for just one volley or a partial pickup.

</div>
</div>

## Before the match

**1. Agree with the partner.** They shoot first and tip **as early as they can**, stay off our flower
lane, and park in the **INNER** slot. Show them the partner sheet.

**2. Put the robot on the field** (same spot as Emergency Odo Supporting Shooter).

<div class="side" markdown="1">
<div markdown="1">

![Placement: back flat on the wall, front (turret) to the hive, equal 1 in gaps to the flower and the center seam](img/supporting-shooter-placement.svg)

</div>
<div markdown="1">

- **Red:** at the **scoring-end** wall. **Blue:** at the **audience** wall.
- **Back flat on the wall**. The **front** (turret with the camera, and the intake) **faces the hive**.
- **Between the flower and the center seam, same gap both sides: about 1 in (2.6 cm).**
- Exactly **4 pollen** loaded. **Not touching the flower.** Not in the loading zone.
- **Drainer up**, servo plugged in. **Fresh battery.**

</div>
</div>

**3. On the Driver Hub**, pick **Emergency Secondary Shooter + Flower** (group 3 Emergency).

**4. Press INIT. Then hands off.** The robot zeroes its
position at INIT. If it gets moved afterwards, set it back in place and hold it still for a second: it
zeroes itself again. START also takes wherever the robot sits as its start, so **place it exactly**.

**5. Pick the alliance, every INIT.** Row 1: D-pad **LEFT = RED**, **RIGHT = BLUE**.

<div class="page-break"></div>

**6. Check the screen:**

| Line | Should say |
| --- | --- |
| Status | `READY` |
| Row 1 Alliance | `RED scoring-side cell (tags 30-33)` or `BLUE audience-side cell (tags 38-41)` |
| BUILD / RUN | `pollen-hive-v75` / `MATCH / LIVE` |
| SETTINGS | `all defaults` (or only the change the coach asked for) |
| Hive cell camera sees | Our cell's name and **DOWN** (it starts down). Not `NO CAMERA`, and not UNKNOWN for long. |
| Camera calibration | tilt and lens numbers (not `NOT CALIBRATED`) |
| Odometry | `READY` |

**7. Press START** when the match starts. Sitting still at first is correct.

## Options (INIT rows, in screen order)

D-pad up/down = row, left/right = change, LB/RB = jump 5. **Triangle** = this row to default. **Circle** = all
route rows to default (keeps alliance and camera). **Square = save on the Hub for every later INIT:
only if the coach says.** There is no Execution row: every auto always runs LIVE.

| Row | Setting (default) | What it does |
| --- | --- | --- |
| 1 | Alliance (choose) | Which cell the camera watches. Every INIT. |
| 2 | Launcher ticks/s (1060) | Flywheel speed, steps of 20. |
| 3, 4 | Launcher P / F (150 / 14.5) | Wheel speed control. Leave both at defaults unless testing. |
| 5, 6 | Beta flower left-right / forward-back cycles (2, 2) | Two lateral and two cleanup cycles. Count actual pickups. **Forward-back 0 = flower drain off:** after its shot the robot stays at the start until park time, then parks. The INIT Plan line says FLOWER DRAIN OFF. |
| 7 | Match collection entry left cm (-34.06) | Lines the drainer up with the flower. Only with a programmer, after a miss. |
| 8 | Match travel and park power (1.00) | Driving speed. |
| 9, 10 | Beta first / second agitator feed s (3, 3) | Length of each volley. These are the Match values. |
| 11 | Park by (working) s (29) | Target stop time from START while collecting, feeding or clearing. |
| 12 | Clear-out s after volley (3) | Launcher + agitator keep running to empty the robot. 0 = off. |
| 13 | Start delay s (0) | Not needed: it already waits for the tip. |
| 14 | Park by (idle) s (27) | Earlier target when waiting. Limited to the working target. |
| 15 | Park drive estimate s (3.47) | Time from shot spot to stopped. Recheck on this robot. |

Entry is 41.58 cm forward. The roller can run for 1 s into the return. Check the turret zip tie.

## If something is wrong

| You see | Do this |
| --- | --- |
| `CHOOSE ALLIANCE...` | Row 1: D-pad left (red) or right (blue). |
| `...requires servo pollenDrainer` | Drainer servo unplugged or not configured. It will shoot and park without the flower trip. Fix, or **Emergency Odo Supporting Shooter**. |
| `MOVED since INIT` | Put the robot back in place, hold it still 1 s: `zeroed again`. |
| Odometry not `READY` | STOP, INIT, robot still. Still bad: **Emergency Timed Supporting Shooter**. |
| `NO CAMERA` / `NOT CALIBRATED`, or hive line stuck on `UNKNOWN` | **It will not shoot.** Check the Limelight USB (Hub blue port). Can't fix: **Emergency Odo Supporting Shooter** (shoots on a timer). |
| `CHANGED` the coach didn't ask for | Circle. Ask a programmer before Square. |

**After the match:** check the video; tell a programmer the match number and anything odd. `STORAGE WARNING`
on screen: tell a mentor (the robot still runs).
