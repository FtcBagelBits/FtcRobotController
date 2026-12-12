# Beta Primary - Angled Garden

**2 Beta Test • Shoot first • INNER park** &nbsp; Use this to test the corner ball. This is a different pickup from **Primary Shooter - Angled Left**. Both shoot from the same spot.

## Place and verify

- Use sheet 8 placement. Red starts at the audience wall, blue at the scoring end. Back flush, turret zip-tied toward the hive. Leave **1 in to the center seam**.
- Select **Beta Primary - Angled Garden**. INIT and keep still. Row 1 left RED (34–37), right BLUE (42–45). Check **READY**, **MATCH / LIVE**, Pinpoint READY and **garden AT AN ANGLE** in Plan.
- Read CHANGED aloud. Until this mode has its own save, it loads non-pickup changes from Primary Angled, including feed times. Square saves this route and the shared camera settings.

## How it gets the corner ball

| Watch | What should happen |
| --- | --- |
| Shot | Move 8 in off the wall and 10.5 in left. Aim 12.7° right. Shoot without a camera wait. Count all four exits. Clear-out can continue during the turn. |
| Entry | Turn the intake toward the end wall, reach the garden and find the side wall. Move away slightly and turn **11°** toward the side wall so the frame corner trails the intake. |
| Pass | Drive inward once and straighten at the end wall. Watch whether the corner pins a ball. The robot checks travel, heading and clearance. It cannot count pollen. |
| Recovery | A blocked or crooked entry can trigger **one square retry** with up to 3 in of backoff and at least 3.5 s spare beyond the park reserve. Otherwise expect a return or park. |
| Return | Turn back, return to the shot spot, settle and confirm UP for over 1 s before firing. The park deadline can cut the volley short. Partner takes OUTER and clears the garden lane. |

## INIT values to read back

| Row | Default | Check |
| --- | --- | --- |
| 2–7 | 1 in, 0 s, 1060, 150, 14.5, 1.00 | Gap, delay, launcher ticks/s, P, F and travel power |
| 8–12 | 3 s, 3 s, 1, 29 s, 3 s | Feeds, inward passes, working park target and clear-out |
| 13–17 | +10.5 in, 8 in, +2 in, 27 s, 4.1 s | Left, away, aim left, idle park target and drive estimate |
| 22–24 | 11°, 5.75 in, 0.75 in | Entry angle, largest end gap by odometry, corner clearance |
| 34–35 | 34 cm, 108 cm | Entry forward and left. Left is relative to the hive centerline. |

**First trial** — use an empty pickup lane. Then compare with sheet 8 at the same speed and battery level. Watch for a square retry and check the report for GARDEN_RETRY. Stop the test if there is a risk of taking a fifth piece.

**Record** &nbsp; Exits ___ / 4 &nbsp; Corner ball ___ &nbsp; Picked up ___ &nbsp; Retry ___ &nbsp; Stopped ___ s &nbsp; Held ___

<div class="page-break"></div>

# Beta Primary - Side Flower

**2 Beta Test • Shoot first • INNER park** &nbsp; The robot visits the flower on the **left side wall** as seen from the primary start. Tell the partner to leave this lane and the return path clear. They park OUTER.

## Place and verify

- Red starts at the audience wall, blue at the scoring end. Back flush, front to hive, **1 in from the center seam**. Check the turret zip tie and drainer. Test the servo before a loaded run.
- Select **Beta Primary - Side Flower**. INIT, keep still, row 1 left RED (34–37) or right BLUE (42–45). Check **READY**, **MATCH / LIVE**, Pinpoint READY and **SIDE FLOWER** in Plan.
- Check row 11 even if Plan says flower. Zero forward-back cycles disables the trip. A missing configured servo also disables the trip at START. A mapped servo can still fail to move.

## Watch the approach from the side

| Phase | Expected action |
| --- | --- |
| Shoot | Same opening as sheet 8. Move 8 in off the wall, 10.5 in left and aim 12.7° right. First shot skips UP. Count four exits before allowing a loaded pickup test. |
| Line up | Turn to face the side wall, about 90° left of the starting heading. Reach the lineup before lowering the drainer. Look for a centered, level approach. |
| Insert | The robot measures travel from lineup. **Contact before 12 cm or travel reaching 33 cm** ends this attempt. It raises the drainer and tries to clear the site without lateral cycles. |
| Collect | At valid contact the chassis moves side to side twice, centers, withdraws 18 cm and makes two 7 cm cleanup strokes. The roller can run for 1 s into the return. |
| Return | Turn back to the same primary shot. Settle and confirm UP for over 1 s to fire again. Expect a partial load if parking interrupts. Count it before TeleOp. |

## INIT values to read back

| Row | Default | Check |
| --- | --- | --- |
| 2–9 | Same as Angled Garden | Gap, delay, launcher, P/F, travel power and both feed times |
| 10–13 | 2, 2, 29 s, 3 s | Lateral and cleanup cycles, working park target and clear-out |
| 14–18 | +10.5 in, 8 in, +2 in, 27 s, 4.1 s | Left, away, aim left, idle park target and drive estimate |
| 19–21 | 29 cm, 3.5 cm, 0.90 | Seated mark, travel each side, swing power limit |
| 31–32 | 12 cm, 33 cm | Minimum contact travel and maximum approach travel |
| 42–43 | 96.89 cm, 82.48 cm | Forward moves along the wall. More left moves toward the wall. |

**First trial** — leave the flower empty. Check the actual arm clearance and read insertion_cm or the out-of-range distance in the log. This mode also inherits non-pickup settings from Primary Angled until saved separately. Inspect CHANGED before START.

**Record** &nbsp; Entry ___ cm &nbsp; Seated ___ &nbsp; Collected ___ &nbsp; Clear ___ &nbsp; Stopped ___ s &nbsp; Held ___
