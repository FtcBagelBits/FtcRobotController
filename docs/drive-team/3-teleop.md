# PollenBot TeleOp

The driver-controlled part of the match. On the Driver Hub pick **PollenBot** (TeleOp list).
After autonomous it is already selected for you: just press INIT, then START.

![Controller during the match](img/teleop-controller.svg)

**At handoff, assume up to four balls are aboard. If unsure, shoot before using the intake or drainer.**

## Driving and shooting

| Control | What it does |
| --- | --- |
| **Left stick** | Drive forward/back and slide (strafe) left/right |
| **Right stick** | Turn |
| **Cross (A), tap** | Lower the flower drainer and run the intake inward at full power. Tap again to raise it and return intake control to the triggers. |
| **D-pad** | **Up / Down:** nudge the drainer one step (the opposite preset switches intake mode). **Right / Left** (practice): +1 / -1 ball scored on the last volley; Left first = miss (sheet 10). |
| **Right trigger** | Intake in (squeeze harder = faster). Manual agitator power tops out at 0.50. |
| **Left trigger** | Intake out (spits pollen back out) |
| **R1, hold** | Shoot. The launcher spins up, then feeds by itself and keeps feeding until you let go. |
| **L1, hold** | **Unjam, drainer up first** (Square raises it): runs the launcher slowly backwards to push a stuck ball out. While you hold L1 nothing feeds, even if R1 is held too. |
| **Circle, tap** | **Aim AND shoot (new in v55, not field-tested: practice first).** Spins up, turns to our nearest hive cell, sets the launcher speed for the distance, feeds 3 s. Buzz = aiming, blip = aimed, short buzz = feeding, three blips = cannot aim. No camera view: aims by odometry. **R1, L1 or the right stick stop it.** Circle again starts over. Hold still while it feeds. |
| **Square, tap** | **Drainer up** and intake back to the triggers. Cross still toggles up/down. |
| **Triangle** | Does nothing during the match. |

**Light bar:** **green** = camera sees our cell at a distance that has scored; **yellow** = too close
or too far, or odometry only; **red** = cell DOWN or hive not seen.

**Drain a flower:** Lower the drainer, guide it into the flower, then rock the left stick gently left and right. Tap Cross to raise the drainer when finished.

**Shooting with R1:** hold R1 the whole time you want to shoot. Feeding starts as soon as the launcher
is up to speed, or after 3 seconds at most. Let go of R1 to stop.

**Jammed?** Let go of R1 and tap Square (drainer up). Hold L1 for a second or two. You can also squeeze the left trigger to push
balls out of the intake. Let go of L1, then hold R1 to shoot again.

## The INIT menu (before START)

Check the first three rows. Leave the others alone unless the coach asks.

| Row | Default | What it changes |
| --- | --- | --- |
| Launcher ticks/s | 1060 | How fast the launcher spins for **R1** (changes by 20). Circle has its own rows. |
| Drive power | 100% | Lower it for slower, more careful driving. **Check it is 100%.** |
| Circle aim target in left of center | -2.0 (2 in right) | Where Circle aims, in 0.5 in steps. Negative = right. Change if Circle-aimed shots land to one side. |
| Circle feed s / base ticks/s | 3.0 / 1060 | Feed time (**0 = Circle only aims**) and speed at the base distance. All Circle shots long or short: change base. |
| Circle ticks/s per in farther / base distance in | 8 / 40 | Speed added per inch farther than 40 in (taken off per inch closer). **A guess:** far shots short = raise, long = lower. |
| Light green from / to in | 38 / 52 | Light bar green range. Set from the shot chart. |
| Spin-up, agitator, launcher tests | 3.0 s, 1.00, off | Leave alone (see sheet 10). |
| Drainer up / down / step | 0.45 / 0.02 / 0.01 | Raised position, lowered position, and distance per D-pad tap. Leave alone. |

- **D-pad** up/down selects a row. Left/right changes it. **Triangle** restores defaults.
- Check **pollen-hive-v59** and settings each INIT. Changes last until the app restarts.
- Keep still during INIT. Report any `STORAGE WARNING` after the match. You can still drive.

## What the screen tells you during the match

| Feed line says | Meaning |
| --- | --- |
| `off (hold R1; L1 = reverse to clear a jam)` | Not shooting |
| `spinning up` | R1 held, launcher getting up to speed |
| `FEEDING (started at 1.2 s: up to speed)` | Shooting |
| `FEEDING (... spin-up timer)` every time | Launcher never gets fully up to speed. Tell a programmer: check the battery and launcher cable. |
| `Raise drainer (Square) to unjam with L1` | Drainer is down. Tap Square, then hold L1. |
| `REVERSING launcher (L1) - no feed` | Unjamming |
| `Circle shot: spinning up` / `FEEDING (Circle shot)` | Circle is shooting. The **Circle shot** line shows distance, `camera`/`odometry` and speed: tell a programmer which went long or short. |

If launcher speed stays near zero while shooting, ask a programmer to check the encoder cable.
