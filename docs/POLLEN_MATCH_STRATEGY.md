# Match strategy for PollenBot

Team 31452 · December 11, 2026 · Primary Shooter - Angled Left and Secondary Shooter - Angled

**Avoid a fifth ball above all else.** Empty the robot before picking up more pollen.
A pickup is valuable even when there is no time for a second autonomous volley.
Bring as many balls as possible into TeleOp, up to four.

Print [coach calls](drive-team/print/coach-strategy.pdf) and [TeleOp](drive-team/print/3-teleop.pdf).
Use the [baseline sheet](drive-team/print/baseline.pdf) before trusting a route and
the [match record](drive-team/print/match-record.pdf) to compare handoffs.

## Before placing the robot

- Ask when the partner reliably tips. If they can open, consider Secondary (outer park).
  Otherwise take Primary (inner park). Agree on lanes, tip order and who stays clear on return.
- Score pollen in the hive. The garden and the bottom of the flower are pollen sources only.
  The drainer moves under the flower. Skip that trip with **Beta flower forward-back cycles = 0**
  if the lane is blocked or the pickup is unreliable. Recheck at the next INIT.
- Place back to wall, turret toward hive. Read back build, LEFT red or RIGHT blue, tags,
  LIVE and changed rows. Verify last saved alliance in TeleOp before Circle. Use manual
  R1 if wrong or ANY. An emergency auto may leave the old alliance saved.

## Decisions during autonomous

| Situation | Plan |
| --- | --- |
| Four preloads aboard | Keep the intake off on the trip to the shot. Primary shoots first. Secondary waits for our cell to stay UP. |
| First volley finished | Keep the launcher and agitator running together to clear stragglers. The default is three seconds. Driving and turning can overlap this step. |
| Enough time to reach pollen and park | Go to the garden or flower even if the full return volley will not fit. Start pickup only after clear-out ends. |
| Too late to reach pollen and park | Finish clearing at the shot spot as time allows. Skip the collection trip and park. |
| No first volley, no positive launcher reading during feed, or no agitator command during feed | Skip collection. Assume the preloads may still be there. |
| Loaded after pickup | Primary needs its cell UP again. Secondary assumes it stayed UP. The park deadline can interrupt either feed. Treat the remaining load as unknown. |
| TeleOp begins with an uncertain count | Treat the robot as full. Shoot before running the intake or lowering the drainer. |

## What v75 can verify

The controller knows the commands it sent and the measured flywheel speed. It cannot count
balls, confirm that the agitator moved, detect every jam, or tell whether the flower released
more than four. The intake helps during a stationary volley. It stays off during clear-out and ordinary travel. A successful flower pickup can continue running the roller for 1 s into the return. During collection the intake runs at full power, including
whenever the drainer is down. Below 300 ticks/s the pickup can run the agitator at 0.25. A detected jam can reverse both motors briefly.

The time check budgets the longer of clear-out and travel to the pickup, then an estimated
2.5 seconds to begin the garden pass or 3.5 seconds to reach the first lateral pickup stroke, extra time for angled entry when selected, the
return route, and the usual parking reserve. These are simulator estimates. The live park
deadline can cut short any phase. A setting of zero for flower forward-back cycles still
disables the trip.

## Finish parking by the target time

In the collection autos, set **Park by (working) s** to 29 and **Park by (idle) s** to 27
by default, measured from AUTO START. Adjust either in half seconds. Idle is capped at the
working time. A saved old margin converts to a working target of 30 minus that margin.
Read the effective times on INIT. The 30 s stop and park locations are unchanged.

- A pickup, return, volley, clear-out or confirming UP gets the working budget.
- Waiting for UP with no ready signal, waiting for speed past spin-up or sitting after
  clear-out uses the idle budget. If work ends after the idle departure time, leave immediately.
- Subtract the **Park drive estimate s** from the target for a direct park. Longer planned
  travel wins. From pickup, also allow the remaining return, turns and settling.
  Time first PARK to fully stopped in the intended slot and check the footprint. A finished
  route cannot tell us whether we actually parked.

Compare partner timing with `bash tools/ftc.sh routes secondary-angled sweep` or try
`bash tools/ftc.sh routes primary-angled sweep 28 26`. See [simulated examples](research/meet-3-strategy.md).

## Endgame belongs to the coach

Track LEAVE and PARK for both robots in AUTO. If both do both, SWARM is already secure
at the meet threshold of 16. Otherwise assign the necessary TeleOp parks. Track alliance
tips and count pollen that stay in the current UP cell. At 30 s left, say the plan. Call
**SHOOT** or **PARK NOW** before the last safe return. The driver watches the lane.

At 3 or 6 tips, favor a realistic next tip for the extra qualifying RP. If our park
completes SWARM, favor securing it unless the match score demands the shot. Otherwise
use [Lev's four-ball table](drive-team/coach-strategy.md). Seven in the cell usually
means park. Three more that stay in the cell beat parking by a point.

## First field checks

1. Run both routes empty. Verify the new turn locations, turret direction, and park slots.
2. With four preloads, count how many leave before pickup. Watch for late balls during
   the turn. If any stay inside, resolve that before practicing with a populated pickup.
3. Try an early tip, a tip around 10 seconds, and a tip around 19 seconds. Record the
   first useful pickup time, balls held at the end, and whether the robot parked.
4. If a loaded run risks a fifth ball, stop the run and review intake timing and physical
   capacity. Never infer the count from the feed timer or flywheel dips alone.

See [hive testing](POLLEN_HIVE_TESTING.md) for settings and [turret baseline](POLLEN_TURRET_BASELINE.md)
for the mechanical assumptions. TeleOp remains driver-controlled.

## Handing off to the driver

During the eight-second transition, allow no powered motion. In PollenBot, START raises the drainer. The turret is zip-tied forward. Wait for the TeleOp signal. Use INIT in the break only if it stays still.
Count all exits,
including late ones. Square raises the drainer. A down drainer overrides reverse intake.

The four-ball precautions above describe the match collection autos. Some fallback paths still call
`PollenConfig.autoIntakePower` while driving. Check the chosen mode on an empty lane before relying on it.
