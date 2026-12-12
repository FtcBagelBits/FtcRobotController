# 10. Shot practice: marking shots, shot chart, light

Practice only, PollenBot TeleOp, one controller. The driver shoots from many distances and marks,
after each volley, how many balls went in. The robot records the marks with the distance and
flywheel speed of every shot.

## Before you start

- Full battery. Check the saved alliance. Circle uses 1040 ticks/s at 50 in, +8 per extra inch and a 2 in left aim offset.
- Pick **PollenBot**, INIT, check the Build line says `pollen-hive-v75`, START.
- A second student watching the hive and calling out the count makes marking easier.

## Marking a shot (D-pad Right / Left)

After **every** volley (R1 or Circle), before the next one:

| Tap | Records |
| --- | --- |
| **D-pad Right** once per ball that went in | 1, 2, 3, 4 scored |
| **D-pad Left** once, for a volley with no ball in | 0 scored (a miss) |
| **D-pad Left** after some Rights | one fewer (fix a mistake) |

The controller blips once per ball (a long buzz = 0). Taps always go to the **latest** shot. The
Driver Hub **Shots** line shows the shot number, distance and `scored ?` until you mark it.
D-pad Up / Down still nudge the drainer, so press Right and Left squarely.

## Shots from many distances

1. Load 4 balls. Drive to a spot, wait for the **Light** (the controller's light bar), tap **Circle**.
   Hold still while it feeds. Then mark the shot.
2. Shoot from about **35, 40, 45, 50, 55, 60 and 70 in** (the Circle shot line shows the distance).
   At least 3 volleys at each. Some R1 volleys too: they show what the fixed 1040 does.
3. If a shot goes long or short, say so out loud for the video.

| Light | Means |
| --- | --- |
| Green | The camera sees our cell, it is not DOWN, and the distance is in the green range (38-52 in) |
| Yellow | The camera sees it from too close or too far, or only the odometry knows where it is |
| Red | Our cell is DOWN, or the hive has not been seen yet this run |

## After practice (programmers)

`bash tools/ftc.sh logs ...` after STOP, then read `shot-summary.md`: balls scored per shot for each
5 in of distance, and `shots/shot-chart.svg` (distance against flywheel speed with the Circle line).

- Far shots short and close shots fine: raise **Circle ticks/s per in farther**. Long: lower it.
- Set **Light green from / to in** to the distances that scored best.
- For controlled tests use Calibration Launcher: **Agitator back-off** (first ball falling out; check
  slow-motion video first) and **Launcher P / F / F follows battery** (see
  `docs/POLLEN_ROBOT_BEHAVIOR.md`). Leave them at their defaults for matches until tested.
