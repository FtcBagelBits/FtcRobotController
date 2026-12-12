# PollenBot TeleOp

**Wait for the TeleOp signal to press START** (START raises the drainer). INIT during the break only if motionless. Check **Circle aims at** for our color. Wrong or ANY? Use R1.

![Controller during the match](img/teleop-controller.svg)

**Unknown load = full.** Empty before pickup. Fifth? Release R1 and R2, tap Square, cancel Circle with L1 if active, reverse with L2 immediately.

## Driving and shooting

| Control | What it does |
| --- | --- |
| **Left stick** | Drive forward/back and slide (strafe) left/right |
| **Right stick** | Turn |
| **Cross (A), tap** | Toggle drainer. Down forces full intake. Up returns control to the triggers. |
| **D-pad** | Up/down nudges drainer. Practice only (sheet 10) — right/left adds/removes one scored ball. Left first marks a miss. |
| **R2 (right)** | Intake in (squeeze harder = faster). At full R2 the agitator runs at 0.25 by default. |
| **L2 (left)** | Intake out (spits pollen back out) |
| **R1, hold** | Shoot. Spins up, then feeds until you let go. |
| **L1, hold** | Unjam with drainer up. Reverses launcher slowly. Overrides R1. |
| **Circle, tap** | **Aim AND shoot. Practice first.** Turns to our nearest cell, adjusts speed for distance, feeds 3 s. Uses odometry if blind. Buzz, blip, short buzz for aiming, aimed, feeding. Three blips mean failure. Hold still. Right stick cancels. R1/L1 take over. Circle restarts. |
| **Square, tap** | **Request up.** Ends forced intake. Shooting still leaves clearance. |
| **Triangle** | Does nothing during the match. |

**Light bar** — green means the camera sees our cell in range. Yellow means outside range or odometry only. Red means DOWN or unseen. Green alone cannot confirm UP.


**Shooting with R1:** hold R1 the whole time you want to shoot. Feeding starts as soon as the launcher
is up to speed, or after 3 seconds at most. Let go of R1 to stop.

**Jammed?** Let go of R1 and tap Square (drainer up). Hold L1 for a second or two. You can also squeeze the left trigger to push
balls out of the intake. Let go of L1, then hold R1 to shoot again.

<div class="page-break"></div>

## PollenBot • INIT and troubleshooting

Check speed, drive power and aim. Leave the others alone unless the coach asks.

| Row | Default | What it changes |
| --- | --- | --- |
| Launcher ticks/s | 1040 | How fast the launcher spins for **R1** (changes by 20). Circle has its own rows. |
| Drive power | 100% | Lower it for slower, more careful driving. **Check it is 100%.** |
| Circle aim target in left of center | +2.0 (2 in left) | Where Circle aims, in 0.5 in steps. Negative = right. Change if Circle-aimed shots land to one side. |
| Circle feed s / base ticks/s | 3.0 / 1040 | Feed time (**0 = Circle only aims**) and speed at the base distance. All Circle shots long or short: change base. |
| Circle ticks/s per in farther / base distance in | 8 / 50 | Speed added per inch farther than 50 in (taken off per inch closer). **A guess:** far shots short = raise, long = lower. |
| Light green from / to in | 38 / 52 | Light bar green range. Set from the shot chart. |
| Spin-up, agitator, launcher tests | 3.0 s, 1.00, off | Leave alone (see sheet 10). |
| Agitator power during intake | 0.25 | At full R2. Range 0–0.50. This is separate from feeding. |
| Launcher P / F | 150 / 14.5 | Leave battery correction off unless testing. |
| Drainer up / down / step | 0.45 / 0.02 / 0.01 | Raised position, lowered position, and distance per D-pad tap. Leave alone. |

- **D-pad** up/down selects a row. Left/right changes it. **Triangle** restores defaults.
- Check **pollen-hive-v75** and settings each INIT. Changes last until the app restarts.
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

## Cross runs the roller but the drainer stays up

Cross (PS5 ×, gamepad A) toggles the **command**. With shooting off, tap Square, then Cross. Check **Drainer** for UP 0.450 and DOWN 0.020. Down forces the roller on even if the servo never moves. While shooting, **PARTLY DOWN** is normal. The up request moves 20% toward down (0.364) for clearance.

If the numbers change without motion, STOP. Check the linkage, plug and configured **pollenDrainer** on Control Hub servo port 0. Use **Calibration Drainer Servo** in the pit. Servo current covers all ports. It cannot confirm arm position.

**BRAKING** can appear 1.5 s after shooting stops. R1 or L1 cancels braking. If speed reads near zero during a shot, have a programmer check the encoder cable.
