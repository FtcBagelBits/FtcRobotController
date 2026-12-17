# Read your first PollenBot program

Start with one question. **When I tap Cross, why does the intake start?**

Open [PollenBot.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/PollenBot.java).
Find `loop()`. The Robot Controller calls it again and again while we play.
Each pass reads sensors, responds to the driver, runs the motors and records what happened.

1. In `readDrainerButtons()`, Cross changes `drainerDown` once per press.
   Holding the button for ten loops still counts as one press.
2. Follow `motors.moveArm()` into [PollenDriverMechanisms](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/PollenDriverMechanisms.java).
   It sends the servo a position that allows clearance when shooting.
3. In `motors.rollers()`, follow `drainerDown` into `intakePower()` in
   [PollenTeleOpTuning](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pollen/PollenTeleOpTuning.java).
   Lowering the arm normally starts the intake. What happens if you squeeze L2?
4. Find `log.watchDrainer()` and `log.record()` in
   [PollenDriverLog](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/PollenDriverLog.java). A servo command tells you what
   we asked for. You still have to look at the arm to know if it moved.

### One driver, one controller

| Control after START | What to follow |
| --- | --- |
| Left stick and right stick | Drive and turn. Right stick cancels automatic aiming |
| Cross, Square, D-pad up/down | Toggle the arm, raise it, or nudge it |
| R2 and L2 | Intake in and out |
| R1 and L1 | Shoot or clear a jam. L1 cancels feeding. Raise the arm before reversing |
| Circle | Aim with the chassis and use the distance shot if enabled |
| D-pad right or left | Mark a ball scored or subtract one. Left first marks a miss |

During INIT the D-pad changes settings instead. Check the build and changed
rows before START. For practice see [short calibration runs](REBUILD_CALIBRATION.md).

### Follow one Circle press into the download

Open [PollenDriverAim](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/PollenDriverAim.java).
In `turn()`, find `startCircle()`. The camera or a remembered cell helps us aim.
If the robot starts a distance shot, `PollenBot.launch()` checks it each loop.
When feeding begins, `trackShots()` starts a volley. `markScore()` lets you tell
the robot what went in. Calibration Hive Aim uses the D-pad to pick a sensor instead.

Open the [December 12 TeleOp timeline](../runs/2026-12-12/teleop-20261212-103143/timeline.csv)
from 10:31 a.m. (v81). Search for `SHOT_START n=2` to follow the second Circle
attempt. Times are in seconds from START.

| Seconds | Event | What did we learn? |
| ---: | --- | --- |
| 43.1129 | SHOT_START | The camera measured 49.0 inches, so the target was 1,032 ticks/s |
| 46.1289 | SHOT_SPEED | A new reading of 48.9 inches changed the target to 1,031 ticks/s |
| 46.1405 | SHOT_FEED | The wheel measured 1,040 ticks/s, close enough to start feeding |
| 49.1465 | SHOT_DONE | The program finished the feed command |

How many went in? The driver left no score marks, so we cannot tell. Find
`SHOT_CANCEL n=3` to see what happens when the driver turns during the next feed.
The [download](POLLEN_LOGGING.md) now puts each attempt on one row.

### What if a position reading fails?

In TeleOp, keep driving with the sticks. The program checks again every quarter
second. When the Pinpoint returns, let the camera see your cell again before you
rely on the remembered location. The recording tells you when position went
missing and when it returned.

### How can the robot play without a driver?

Our partners decide who shoots first. We start with four pollen, so we must
clear our load before collecting again. The camera tells us when our cell is UP.
Odometry tells us where the robot is and which way to point.

| Follow the robot | Primary Flower Auto | Secondary Shooter - Angled |
| --- | --- | --- |
| Get to the shot | Move to our spot and aim | Clear the wall, move to our spot and aim |
| First volley | Our cell starts UP | Wait for the partner to tip our cell UP |
| Pick up if possible | Side flower | End flower |
| Shoot again if time allows | Wait for UP | No second wait |
| Park | Inner spot | Outer spot |

Open [PollenHiveAuto](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pollen/PollenHiveAuto.java).
A **phase** is the job the robot is doing right now. Find `act()` and read just the
phase names. Then find `checksHive()` to see the two waits in the table.
`leaveTimeToPark()` runs before every action with a usable position. If the cell
never tips, the robot can still park. If position disappears, the wheels wait for
it to come back. The match clock keeps running.

Try predicting what happens when the first tip comes late. On a configured laptop,
`bash tools/ftc.sh routes secondary-angled sweep` runs the computer model.
Compare the feed time and park time. A feed command is not a count of points.

Use the [code map](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pollen/README.md)
when you need another file. Leave the camera math and log writers for later.
