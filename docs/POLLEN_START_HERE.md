# Read your first PollenBot program

Start with one question. **When I tap Cross, why does the intake start?**

Open [PollenBot.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/PollenBot.java).
Find `loop()`. The Robot Controller calls it again and again while we play.
Each pass reads sensors, responds to the driver, runs the motors and records what happened.

1. In `readDrainerButtons()`, Cross changes `drainerDown` once per press.
   Holding the button for ten loops still counts as one press.
2. In `moveDrainer()`, the program sends a position to the servo.
3. In `runIntakeAndAgitator()`, follow `drainerDown` into `intakePower()` in
   [PollenTeleOpTuning](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pollen/PollenTeleOpTuning.java).
   Lowering the arm normally starts the intake. What happens if you squeeze L2?
4. Find `record()`. It leaves clues on the Hub. A servo command tells you what
   we asked for. You still have to look at the arm to know if it moved.

### One driver, one controller

| Control after START | What to follow |
| --- | --- |
| Left stick and right stick | Drive and turn. Right stick cancels automatic aiming |
| Cross, Square, D-pad up/down | Toggle the arm, raise it, or nudge it |
| R2 and L2 | Intake in and out |
| R1 and L1 | Shoot or clear a jam. L1 cancels feeding. Raise the arm before reversing |
| Circle | Aim with the chassis and use the distance shot if enabled |

During INIT the D-pad changes settings instead. Check the build and changed
rows before START. For practice see [short calibration runs](REBUILD_CALIBRATION.md).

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
