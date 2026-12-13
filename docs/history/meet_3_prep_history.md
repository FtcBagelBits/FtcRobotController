# Meet 3 prep history: Wednesday Dec 9 to competition day

This is the story of how the robot code got ready for Meet 3. It covers every change from
Wednesday, December 9, 2026 through Saturday, December 12, 2026 that was **on the robot at
the meet**. The robot finished the day on build **`pollen-hive-v84`**, which was merged into
`main` on December 13 ([PR #34](https://github.com/FtcBagelBits/FtcRobotController/pull/34)).

All times are Pacific, taken from the laptop's session logs and Git history.
"Installed" means the new app was put on the Control Hub.

## The short version

In four days the robot went from "the old code on a rebuilt robot" to a match-ready robot.

1. **Wednesday and Thursday:** the hardware changed (camera moved up, new servo ports). The code
   was updated to match.
2. **Friday daytime, no robot:** the code was rewritten for the rebuilt robot. The turret
   shoots out of the front, and the robot turns around to collect.
3. **Friday evening, robot on the table:** 12 installs in about 3.5 hours (v60 to v73). Each
   test run was downloaded, a problem was found and fixed, and the result was installed again.
4. **Friday night, no robot:** two new beta primary autos, one of which became the match
   primary the next day.
5. **Saturday, meet day:** the team picked **Primary Flower Auto** as the match primary and
   made it shoot softer, park better, and never give up on parking.

## Highlights

The changes that mattered most at the meet, in order of how much they mattered:

1. **The auto never gives up on parking (v62, v81, v82).** Before, one problem (a drifting
   turn, a robot moved after INIT, a ball jamming a turn) could freeze an auto for the
   rest of the 30 seconds. Now it retries, skips what it can't reach, sidesteps, and parks.
   In simulation it parked in all 2,772 runs with problems added on purpose.
2. **Primary Flower Auto became the match primary (v74, v79).** Instead of the garden, the
   primary drains the flower on our side wall, using the moves the secondary already had.
3. **The code was rebuilt for the turret robot (v58, v65).** The robot shoots out of the
   front and turns around to collect. The turret is zip-tied facing forward, so the code
   never moves it; Circle aims by turning the whole robot.
4. **Steadier shots (v70, v80).** Stronger launcher speed control (P 150, F 14.5) keeps
   the flywheel on target between balls. Primary autos shoot at 1020, the secondary at 1060.
5. **The drainer works again (v66).** It wouldn't move on servo port 0, even with a
   known-good servo. Moving it to **port 5** fixed it. The current readout added in v64 is
   how we found it.
6. **Fewer jams (v67, v73).** The agitator runs gently (0.25) while collecting, never while
   the flywheel is still turning, and the intake and agitator back up together when either
   locks.
7. **The flywheel brakes after shooting (v68, v69).** The rebuilt robot has a much heavier
   flywheel, which coasted for 12 to 14 s after shooting. Braking stops it in a few seconds.
   About 40 % of Friday's intake time had been while the wheel was still spinning down,
   when it can grab a ball and throw it.
8. **Easier draining in TeleOp (v76, v77).** With the drainer down, the agitator turns
   without holding R2, and L2 pushes balls back out. Both are INIT rows, ON by default.

## What was on the robot when

| When | Build | What changed |
| --- | --- | --- |
| Wed Dec 9, 6:39 pm | v57 | Camera height updated after the Limelight was moved up |
| Thu Dec 10, 7:00 pm | (same build) | Servo port notes: drainer on port 0, turret on port 1 |
| Fri Dec 11, 5:04 pm | v60 | First build for the rebuilt robot goes on (v58 to v60 were written earlier that day) |
| Fri Dec 11, about 5:25 pm | v62 | Match autos never just stop: they recover or park |
| Fri Dec 11, 5:46 to 6:15 pm | v63 to v66 | Drainer servo hunt: current readout, turret code removed, drainer moved to port 5 |
| Fri Dec 11, 6:37 pm | v68 | Gentler agitator during intake (0.25), flywheel brakes after R1 and Circle |
| Fri Dec 11, 6:46 pm | v69 | Autos brake the flywheel too |
| Fri Dec 11, about 7:10 pm | v70 | Stronger launcher speed control |
| Fri Dec 11, 7:33 pm | v71 | Primary parks 3 in farther from the side wall, Circle shoots less far |
| Fri Dec 11, 8:04 pm | v72 | Secondary tuning: drainer timing, 2 flower cycles, aim, faster swings |
| Fri Dec 11, 8:21 pm | v73 | Jam fixes and faster secondary. **Last build tested on Friday** |
| Sat Dec 12, 9:17 am | v76 | v74 and v75 beta autos, plus new TeleOp drain options (off) |
| Sat Dec 12, 9:22 am | v77 | TeleOp drain options switched ON by default |
| Sat Dec 12, about 9:36 am | v78 | Primary autos shoot at 1000; flower primary parks 3 in closer to the side wall |
| Sat Dec 12, 9:37 am | v79 | **Primary Flower Auto becomes the match primary** (a rename) |
| Sat Dec 12, 10:03 am | v81 | A blocked turn no longer stops the auto; primary speed 1020 (from v80) |
| Sat Dec 12, 11:24 am | v82 | Missing a waypoint or the shooting spot still parks |
| Sat Dec 12, 11:32 am | v84 | Intake runs backwards while parking (INIT row, default ON). **Final meet build** |

v61, v67, v74, v75, v80 and v83 were never installed on their own. Their changes went onto
the robot inside the next build. v85 to v87 were written after v84 but **never installed**,
so they are not part of this history or of `main`.

## Day by day

### Wednesday, December 9: the camera moved

The Limelight was raised on its mount, keeping the same tilt. The code uses the lens
height to work out how high each AprilTag is, and that's how it tells whether our hive cell
is UP or DOWN.

- **v57:** lens height changed from 11.75 in to **15.5 in**. Nothing else changed: same tilt,
  and distance-based aiming never used this number.
- **Why it matters:** with the old number, every tag would have looked 3.75 in too low, so
  the robot could think the cell was DOWN when it was UP.

### Thursday, December 10: servo ports

The code notes were updated for the rebuilt robot: drainer on servo port 0, turret on
port 1. The code finds servos by **name** ("pollenDrainer", "turret"), and the port lives in
the hub's robot configuration. That matters on Friday.

### Friday, December 11, daytime: code for the rebuilt robot (no robot)

The robot had been rebuilt with a **turret launcher that shoots out of the front**, with the
camera on top and the intake on the same end.

- **v58, turret baseline:** every auto now starts with the front (turret) facing the hive. To
  collect, the robot **turns around** so the intake faces the wall, collects, then turns back
  to shoot. Launcher speed 1060 ticks/s for the new, heavier flywheel.
- **v59, four-ball strategy:** the robot shoots its 4 preloads before picking up, because the
  rules allow at most 4 game pieces inside. It also skips a late turnaround if that would cost
  the park, and allows 1 in of drift during turns.
- **Docs and tools:** [Team constraints](../TEAM_CONSTRAINTS.md) (game rules we design
  around, one controller, INIT rules) and the route planner (`bash tools/ftc.sh routes`).
  The route planner prints each auto's trip and a simulated run.
- **v60, park timing:** two INIT rows, "Park by (working)" and "Park by (idle)", say when the
  robot must be parked. The robot leaves for the park early enough to make it.

All of this was written and tested on a computer only. Nobody had run it on the robot yet.

### Friday, December 11, evening: robot on the table (v60 to v73)

This was the big session. The loop each time: **run on the robot → STOP → download the
diagnostics → find the problem → fix → install**.

**v60, first runs (5:04 pm).** Neither auto parked.
- The primary quit halfway through its first turnaround with "Turn drifted out of position".
- The secondary refused to start because the robot had moved slightly after INIT.

**v62, "never just stop" (about 5:25 pm).** The team's rule: after START, the robot must always
recover or park.
- Turns correct their position as they go. A failed move is retried once, then the robot
  parks.
- Wherever the robot sits at START becomes zero (`PollenPoseGuard`), so **place it carefully**.
- If nobody chose an alliance, the camera picks our hive cell instead of refusing to run.
- A stuck agitator backs up and tries again.
- An old saved launcher speed (1140, for the old flywheel) is ignored.

**v63 to v66, the drainer mystery (5:46 to 6:15 pm).** The drainer arm wouldn't move.
- **v63:** the drainer drops 20 % while the launcher spins, so the raised arm doesn't block
  the shot.
- **v64:** PollenBot shows the servo's electrical current. The readings stayed at about
  11 mA: the servo was getting a signal but doing no work.
- **v65:** the turret was zip-tied facing forward, so **all turret movement code was
  removed**. Circle aims by turning the whole robot.
- **v66:** a known-good servo also failed on port 0, so the drainer moved to **port 5**.
  **That fixed it.**

**v67 and v68, intake and flywheel (6:37 pm).**
- Balls were being pushed past the flywheel while intaking. The agitator during intake
  went down from half power to **0.25**, with a TeleOp INIT row to tune it.
- After R1 or Circle, the flywheel **brakes to a stop** 1.5 s later (`PollenFlywheelBrake`).
  The new flywheel is much heavier than the old one, so it kept spinning for 12 to 14 s
  after a shot.

**v69 (6:46 pm).** The autos brake the flywheel too. The default speed briefly went to 1100.

**v70, stronger launcher control (about 7:10 pm).** Shots weren't consistent within a volley.
- Launcher P went from 40 to **150** (how hard it recovers after each ball) and F from 12.5
  to **14.5** (base power), with INIT rows for both.
- The target went down to 1040, because the stronger control actually reaches its target.
  The old control ran about 5 % slow.

**v71 (7:33 pm).**
- The primary had parked 3 in too close to the side wall, so its park spot moved **3 in
  farther away**.
- Circle was shooting too far. It now uses R1's speed at 50 in, not 40 in.

**v72 (8:04 pm), secondary tuning.**
- The drainer stays fully up until the robot reaches its flower lineup spot.
- Autos shoot at **1060**. Flower forward-back cycles go from 1 to **2**.
- The aim moves 2 in left. Flower swings are faster.
- A fix for a turn that got stuck, and the Pinpoint odometry recalibrates at INIT if its
  heading drifts.

**v73 (8:21 pm), jams and speed.** The secondary sometimes jammed after its first shot.
- The agitator turns gently (0.25) while collecting, but only once the flywheel has nearly
  stopped.
- If the intake or agitator locks up, **both back up together** (`PollenJamClear`). Before,
  only the agitator backed up, so the intake kept pushing balls into it.
- Time savers for the secondary: the hive check starts during the last 6 in of the drive,
  the robot turns toward the target on the way to the spot, and it pushes at the flower
  0.4 s less. The second volley now starts about 2.8 s earlier.

v73 ran well. It was the last build tested on Friday.

### Friday, December 11, night: two beta primaries (no robot)

- **v74:** the autos now actually read the camera during the drive to the first shot spot.
  v73 had added that early hive check, but the camera picture never reached it.
- **v74, two new betas:**
  - **Beta Primary - Angled Garden:** enters the garden turned 11° toward the side wall.
  - **Beta Primary - Side Flower:** drains the **flower on our side wall** instead of the
    garden, using the secondary's flower moves.
- **v75:** the secondary goes back to v73's camera timing. Both betas get guards: one
  retry if blocked in the garden, and limits on how far the flower pickup goes in.
- **Drive-team guides** were refreshed and reprinted for v75.

### Saturday, December 12: meet day

**Morning setup.**
- **v76 (9:17 am):** the v74 and v75 betas go on the robot. With every new option off, the
  standard autos drive exactly like v73. Two new TeleOp INIT rows:
  - **Agitator on while draining:** with the drainer down, the agitator turns without
    holding R2, but never while the flywheel is still turning.
  - **L2 reverses roller while draining:** L2 pushes balls back out with the roller as
    well as the agitator.
- **v77 (9:22 am):** both drain rows are now **ON** by default.
- **v78 (about 9:36 am):** the team chose the side-flower primary for matches.
  - **Every primary auto shoots at 1000** (the secondary stays at 1060, TeleOp at 1040).
  - The flower primary parks **3 in closer to the side wall**.
- **v79 (9:37 am):** a rename. Beta Primary - Side Flower is now **Primary Flower Auto** in
  the Match group. The old match primary is now **Beta Primary - Original Garden**.

**Between matches.**
- **v80, not installed alone:** primary speed **1020**. 1000 was a little soft, and 1120
  was considered and rejected.
- **v81 (10:03 am), a ball jammed the turn.** In one flower run, a nectar ball stopped the
  turn away from the flower 6 to 8° short. The robot kept pushing until time ran out: no
  second shot and no park. Now, if a turn makes no progress for 0.6 s, the robot **drives
  away at the angle it has** and straightens up later.
- **Hardware finding, not code:** two secondary runs failed because the **back right
  wheel was slipping**. The downloads showed that wheel spinning fast while the robot sat
  still. The team repaired it.
- **v82 (11:24 am), "always try to park":** the team's rule was *if we can't get to the
  shooting spot, we still park*.
  - A waypoint that can't be reached is skipped. Parking doesn't need it.
  - If something blocks the park, the robot **sidesteps** and tries another path.
  - A robot that stops just short of a point gets more time per leg.
  - The secondary shoots from within 3 in if it's held off its spot.
  - In simulation, the robot parked in all 2,772 runs with problems added on purpose
    (blocked, bumped, weak wheel, spot taken).
- **v83, not installed alone:** while driving to park, the primary runs the **intake
  backwards** at full power and the **agitator gently forwards** (0.25), only once the
  flywheel has slowed.
- **v84 (11:32 am):** that became an INIT row, **"Reverse intake while parking"**, default
  ON, on primary autos only. **This is the build we finished the meet with.**

## What's in v84, by topic

| Topic | How it works at the end of the meet | Where to look in the code |
| --- | --- | --- |
| Match modes | Primary Flower Auto and Secondary Shooter - Angled | `PollenHivePrimarySideFlowerAuto`, `PollenHiveSecondaryAngledAuto` |
| Facing | Turret (front) faces the hive; turns around to collect | `PollenFacing` |
| Launcher speed | Primary autos 1020, secondary 1060, TeleOp 1040 | `PollenConfig` |
| Launcher control | P 150, F 14.5, both INIT rows | `PollenLauncherPidf` |
| Flywheel brake | Brakes 1.5 s after shooting stops | `PollenFlywheelBrake` |
| Never give up | Retry, skip, sidestep, then park | `PollenHiveAuto`, `PollenHiveMotion` |
| Jams | Intake and agitator back up together | `PollenJamClear`, `PollenAgitatorBackOff` |
| Start position | Wherever the robot sits at START is zero | `PollenPoseGuard` |
| Camera | Lens 15.5 in; hive check starts during the drive | `PollenHiveSettings`, `IsHiveReadyForShot` |
| TeleOp draining | Agitator on and L2 reverse while draining, both ON | `PollenTeleOpTuning` |
| Parking intake | Intake out, agitator in while parking (primary) | `PollenHiveAuto` |

Every change has a comment in the code with its build number. Search for `v81`, for
example, to find the blocked-turn fix.

## Tried and then changed

Good engineering includes undoing things. These were on the robot for a while, then
replaced:

- **Holding the turret straight with its servo (v58):** replaced by zip ties in v65.
- **Drainer on servo port 0:** moved to port 5 in v66.
- **Launcher speed:** 1060 → 1100 (v69) → 1040 with stronger control (v70) → 1060 for autos
  (v72) → 1000 for primaries (v78) → **1020** (v80). Speed and control are linked: the same
  number shoots differently once the control changes.
- **Agitator at half power during intake:** it pushed balls past the flywheel, so it became
  0.25 (v67).

## Lessons for next time

1. **Download after every run.** Almost every fix above started with a diagnostics download,
   not a guess. The current readout found the drainer problem. The wheel speeds found the
   slipping wheel.
2. **Make rules, not just fixes.** "Never just stop" (v62) and "always try to park" (v82)
   each fixed a whole family of problems, not just the one we saw.
3. **New behavior goes behind an INIT row.** v76 added the drain options without changing
   what the robot did by default. Turning them on (v77), or off again at INIT, was one small change.
4. **Small builds, a few changes at a time.** Friday had 12 installs in about 3.5 hours. Each change
   was small enough to test and, if needed, undo.
5. **Hardware can look like software.** The drainer port and the slipping wheel both looked
   like code bugs at first.
6. **Simulation is not the field.** The computer tests caught a lot, but every build still
   needed a real run. The build was always checked on the Driver Hub INIT screen.

## Sources

- Git: commits `f9efd2b` (v57) through `574eee5` (v75 guides) on `meet_3_mods`, and `d06a365`
  (v76 to v84), merged to `main` as `1b655b7`.
- Laptop session logs for Dec 11 and 12: install times and the reasons for each change.
- Downloaded run diagnostics from Dec 11 and 12 (see [Run history](../RUN_HISTORY.md)).
