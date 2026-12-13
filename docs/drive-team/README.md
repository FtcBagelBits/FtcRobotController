# Drive team guides

For the students who run the robot at matches. Use **pollen-hive-v75**. Each [printable guide](print/) fits on a single Letter sheet, some front and back. See the [quick index](event-index.md).

**[Match strategy](../POLLEN_MATCH_STRATEGY.md)** — Clear preloads before pickup. Carry up to four into TeleOp if time runs short.

## Choose a Driver Hub mode

| Group | Autonomous | TeleOp |
| --- | --- | --- |
| 1 Match | Primary Shooter - Angled Left, Secondary Shooter - Angled | PollenBot |
| 2 Beta Test | Beta Primary - Angled Garden, Beta Primary - Side Flower, Beta Primary Shooter - Hero, Beta Primary Shooter - Fast, Beta Secondary Shooter - Out of the Way | |
| 3 Emergency | Emergency Primary Shooter + Garden, Emergency Secondary Shooter + Flower (the straight wall shots), Emergency Odo Shoot + Park, Emergency Odo Supporting Shooter, Emergency Odo Park, and the three Emergency Timed modes | |
| 4 Calibration | Primary or secondary shot only, angled primary, garden pickup, garden + return, flower drain | Hive Aim, Hive Camera, Hive Pipeline Benchmark, launcher, drainer servo, odometry, Pedro Pathing |
| 5 Legacy | | Legacy Lox Drive and Legacy Lox Mecanum use the Lox hardware configuration. |

**Starting a Match or Beta shooter:** Press INIT and use the first row. D-pad **left selects RED**.
D-pad **right selects BLUE**. Check the alliance and tag range on screen before START. Each INIT
requires a fresh choice. A missed choice lets a collection auto use camera detection and can leave the prior TeleOp color. Out of the Way can block. Square saves tuning. Collection autos target a complete stop by 29 s working or 27 s idle. Adjust in 0.5 s steps.

## Print these for an event

| Page | When | Copies |
| --- | --- | --- |
| [Rebuild the baselines](baseline.md) ([PDF](print/baseline.pdf)) | Check current hardware, camera, shots, turnover and parking before matches. | 2 |
| [Partner sheet](../POLLEN_PIT_SHEET.svg) ([PDF](print/pit-sheet.pdf)) | Show our alliance partner our two autos, lanes, slots and timing. Landscape. | 3 (one to hand over) |
| [8. Primary Shooter - Angled Left](8-beta-primary-angled.md) ([PDF](print/8-beta-primary-angled.pdf)) | Match auto when we shoot first. Front and back. | 2 |
| [9. Secondary Shooter - Angled](9-beta-secondary-angled.md) ([PDF](print/9-beta-secondary-angled.pdf)) | Match auto when the partner shoots first. Front and back. | 2 |
| [3. PollenBot TeleOp](3-teleop.md) ([PDF](print/3-teleop.pdf)) | Every match, after autonomous. Front and back. | 2 |
| [Drive coach strategy](coach-strategy.md) ([PDF](print/coach-strategy.pdf)) | Lev’s shoot-or-park table, clock calls, SWARM and partner talk. | 1 per coach |
| [Match record](match-record.md) ([PDF](print/match-record.pdf)) | Spectator records preloads, pickup, handoff and first TeleOp hit. | 1 per six matches |
| [4. Hive match and practice](4-hive-practice.md) ([PDF](print/4-hive-practice.pdf)) | Camera calibration and practice modes, for the pit. | 1 |
| [10. Shot practice](10-shot-practice.md) ([PDF](print/10-shot-practice.pdf)) | Practice: the driver marks balls scored per shot on the D-pad; the controller light; what programmers do with the shot chart. | 1 |
| [6. Emergency Primary Shooter + Garden](6-primary-garden.md) ([PDF](print/6-primary-garden.pdf)) | Emergency: the straight wall shot when we shoot first. Front and back. | 1 |
| [7. Emergency Secondary Shooter + Flower](7-secondary-flower.md) ([PDF](print/7-secondary-flower.pdf)) | Emergency: the straight wall shot when the partner shoots first. Front and back. | 1 |
| [11. Beta pickups](11-beta-pickups.md) ([PDF](print/11-beta-pickups.pdf)) | Angled Garden and Side Flower, one per face | 1 |
| [12. Beta roles](12-beta-roles.md) ([PDF](print/12-beta-roles.pdf)) | Hero, Fast and Out of the Way | 1 |
| [13. Pit tests](13-pit-tests.md) ([PDF](print/13-pit-tests.pdf)) | Isolated calibration checks | 1 |
| [5. Hive benchmark](5-hive-benchmark.md) ([PDF](print/5-hive-benchmark.pdf)) | Camera comparison | 1 |

## Keep in the binder (modes we don't expect to use)

| Page | When |
| --- | --- |
| [Emergency Timed autos](fallback-timed-autos.md) ([PDF](print/fallback-timed-autos.pdf)) | **Emergency only:** the odometry sensor isn't working. |
| [1. Emergency Odo Shoot + Park](1-shoot-and-park.md) ([PDF](print/1-shoot-and-park.pdf)) | We shoot first using the odometry fallback. |
| [2. Emergency Odo Supporting Shooter](2-supporting-shooter.md) ([PDF](print/2-supporting-shooter.pdf)) | Our partner shoots first and we use the odometry fallback. |
| [Park only](fallback-park-only.md) ([PDF](print/fallback-park-only.pdf)) | Testing, or the launcher is broken. |

**Calibration Angled Primary** (group *4 Calibration*) is in the autonomous list too. It is an
experiment for practice, covered on sheets 4 and 13. **Don't pick it for a match** unless the coach says so.

## Setup for Emergency modes

Straight hive routes (6 and 7) use alliance selection and the same LIVE menu as Match.
Triangle resets one row. Check the turret zip tie and camera before START.
Only the Odo and Timed fallbacks use Triangle for all defaults. Check the route and budget after any change. After STOP, record the match number and any warning.

For programmers: edit these Markdown pages, then rebuild the pictures and PDFs with
`python3 tools/draw-drive-team-figures.py && python3 tools/draw-hive-height.py && python3 tools/draw-pollen-pit-sheet.py && python3 tools/build-drive-team-pdfs.py --packet`.
The full reference is the [operating manual](../POLLEN_AUTONOMOUS.md).

[Hive pipeline benchmark card](print/5-hive-benchmark.pdf): timed camera comparison and log download.
