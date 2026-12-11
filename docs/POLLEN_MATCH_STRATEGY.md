# Match strategy for PollenBot

Team 31452 · December 11, 2026 · Primary Shooter - Angled Left and Secondary Shooter - Angled

**Avoid a fifth ball above all else.** Empty the robot before picking up more pollen.
A pickup is valuable even when there is no time for a second autonomous volley.
Bring as many balls as possible into TeleOp, up to four.

## Decisions during autonomous

| Situation | Plan |
| --- | --- |
| Four preloads aboard | Keep the intake off on the trip to the shot. Primary shoots first. Secondary waits for our cell to stay UP. |
| First volley finished | Keep the launcher and agitator running together to clear stragglers. The default is three seconds. Driving and turning can overlap this step. |
| Enough time to reach pollen and park | Go to the garden or flower even if the full return volley will not fit. Start pickup only after clear-out ends. |
| Too late to reach pollen and park | Finish clearing at the shot spot as time allows. Skip the collection trip and park. |
| No first volley, no positive launcher reading during feed, or no agitator command during feed | Skip collection. Assume the preloads may still be there. |
| Loaded after pickup | Shoot again if time and the hive allow. When the park deadline arrives, keep the remaining load for TeleOp. |
| TeleOp begins with an uncertain count | Treat the robot as full. Shoot before running the intake or lowering the drainer. |

## What v59 can verify

The controller knows the commands it sent and the measured flywheel speed. It cannot count
balls, confirm that the agitator moved, detect every jam, or tell whether the flower released
more than four. The intake helps during a stationary volley. It stays off during clear-out,
travel, alignment and parking. During collection the intake runs at full power, including
whenever the drainer is down. The flywheel can coast after the agitator stops.

The time check budgets the longer of clear-out and travel to the pickup, then an estimated
2.5 seconds to begin the garden pass or 3.5 seconds to reach the first flower shake, the
return route, and the usual parking reserve. These are simulator estimates. The live park
deadline can cut short any phase. A setting of zero for flower forward-back cycles still
disables the trip.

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
