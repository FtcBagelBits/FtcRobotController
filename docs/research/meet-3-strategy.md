# Meet 3 • Which load can we promise?

2026-12-11, Codex cloud session. Branch meet_3_mods at 28772ad with the v60 changes.
No robot, laptop or field measurements in this session.

## Decisions and evidence

- [reported] Ari, December 11. The robot has changed extensively for Saturday. Restart the
  baselines. Empty before pickup and use late AUTO time to load up to four for TeleOp.
  Collect pollen from below the flower. The drainer does not shake the flower. Skip flower scoring.
- [reported] Lev via Ari, December 11. With four aboard and time for only one play, compare
  the tip against what the current cell already earns. The drive coach should track this
  while the driver drives. See the [four-ball table](../drive-team/coach-strategy.md).
- [doc] [Manual §10](https://ftc-resources.firstinspires.org/ftc/game/manual-10)
  covers scoring and qualification thresholds. [§11](https://ftc-resources.firstinspires.org/ftc/game/manual-11)
  covers control and transition rules. Check the event version.
- [inferred] If the tip empties a cell holding n pollen, the gain is 20 − 2n. Without a tip,
  add two for each extra pollen that stays. If seven need just one more and a miss gains zero,
  the break-even tip chance against a certain five is 5/6. This is the chance across the
  whole volley. A match win or a ranking point can change the call.
- [inferred] Record successful volleys from the actual spot, including jams. A single
  per-ball accuracy number can hide whole volleys that miss in the same direction.

## What the controller can fit

[repo] v60 PollenHiveAuto and PollenHiveRoute, exercised in the cloud using the desktop
PollenRoutePlan model. Run `bash tools/ftc.sh routes secondary-angled sweep` and repeat
for `primary-angled`. Append `28 26` to try earlier targets. The camera and launcher are
idealized. Only one tip occurs. All times below are seconds from START except feed duration.

| Angled role | Tip | First pickup stroke | Return feed duration | Park starts | Stopped |
| --- | --- | --- | --- | --- | --- |
| Primary | 6 | 10.54 | 0 | 22.90 | 26.88 |
| Primary | Never | 10.54 | 3 | 24.90 | 28.88 |
| Secondary | 6 | 16.10 | 2 | 27.00 | 28.82 |
| Secondary | 10 | 20.08 | 0 | 22.78 | 28.16 |
| Secondary | 19 | None | 0 | 26.18 | 28.02 |
| Secondary | Never | None | 0 | 25.00 | 26.84 |

[repo] At 19 s the first volley and clear-out run past the idle departure time.
Parking starts as soon as they finish. At 10 s the pickup can still help TeleOp.
The model reports commands and route completion. It cannot confirm a single ball or park.

## Decision log

- 2026-12-11, Ari and Lev [reported]. Use pollen and coach calls for Meet 3.
- 2026-12-11, Codex cloud [repo]. Trying 29 s working and 27 s idle with adjustable drive
  estimates. Use the [baseline sheet](../drive-team/baseline.md) to replace assumptions.
- 2026-12-11, Codex cloud [inferred]. Proposed comparison after Saturday with the
  [observer sheet](../drive-team/match-record.md). Group by role and tip time. Compare
  handoff load, both parks and time to first TeleOp hit. Flag uncertain counts separately.
