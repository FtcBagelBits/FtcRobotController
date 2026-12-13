# Pollen code map

Start in [PollenBot.loop](../PollenBot.java) for driving or [PollenHiveAuto.act](PollenHiveAuto.java)
for autonomous. Follow one button or one phase at a time. The [student guide](../../../../../../../../../docs/POLLEN_START_HERE.md)
walks through Cross, a recorded Circle shot and the flower trip.

| I want to understand | Read here |
| --- | --- |
| How the driver and launcher trial run the same motors | [PollenDriverMechanisms](../PollenDriverMechanisms.java) owns launch, moveArm and rollers |
| Where Circle gets a target | [PollenDriverAim](../PollenDriverAim.java) reads position and vision, handles Circle and updates the light |
| How a button becomes a saved event | [PollenDriverLog](../PollenDriverLog.java) takes samples for [PollenTeleOpRecorder](PollenTeleOpRecorder.java) |
| Which plan runs | [Primary](PollenHivePrimarySideFlowerAuto.java) and [Secondary](PollenHiveSecondaryAngledAuto.java) choose a Plan |
| Who waits for a tip | [PollenHiveAuto](PollenHiveAuto.java) has checksHive, decide, act and finishVolley |
| How we recover | In the same file, look for checkForBump, motionFailed, checkParkDeadline and parkNow |
| Where to travel | [PollenHiveRoute](PollenHiveRoute.java) builds toShot, collectionOutbound, collectionReturn and collectionPark |
| How to get there | [PollenHiveMotion](PollenHiveMotion.java) follows a leg. [PollenOdometryDrive](PollenOdometryDrive.java) computes motor power |
| What happens at either flower | [PollenCollectionSequence](PollenCollectionSequence.java) lowers, seats, shakes and withdraws |
| Where hardware meets decisions | [PollenHiveOpMode](PollenHiveOpMode.java) reads the sensors, calls tick, applies commands and logs them |
| How R1 works | [PollenManualLauncher](PollenManualLauncher.java) is shared with [Calibration Launcher](../LauncherTestOpMode.java) |

[PollenHiveHardware](PollenHiveHardware.java) sets up the motors for PollenBot,
the matching stationary launcher trial and both match plans. The launcher uses
speed feedback. Wheels, intake and agitator accept power. Both driver and launcher
practice show the rows from [PollenTeleOpMenu](PollenTeleOpMenu.java) in the order
defined by [PollenTeleOpTuning](PollenTeleOpTuning.java).

## Where to change a number

Start with INIT. Check the units in the row label. A repeated trial from the same
marks is more useful than changing several things at once.

- [PollenConfig](PollenConfig.java) owns the build, wheel mapping and shared mechanism defaults.
  [PollenTeleOpTuning](PollenTeleOpTuning.java) holds the driving menu.
- [PollenHiveSettings](PollenHiveSettings.java) defines shared auto and camera rows.
  Use named keys, never the screen row number. Route geometry and the flower moves
  have their own rows beside the code that uses them. Flower roller power is
  `rollerPower` in practice and `collection.rollerPower` for each match plan.
- [PollenDrainer](PollenDrainer.java) holds shared arm endpoints and shot clearance.
  [PollenOdometryHardware](PollenOdometryHardware.java) applies saved pod offsets over
  [Pedro defaults](../pedroPathing/Constants.java). [PollenHiveStore](PollenHiveStore.java)
  reads and writes the changed rows on the Hub.
- [PollenFacing](PollenFacing.java) converts between route and robot directions.
  Route X is toward the hive and Y is left. Motion uses inches and radians.
  Convert once at the boundary. Keep motor reversals in the device mapping.

## Where to look after a run

The recording and camera helpers are separate so you can skip them on a first read.
See the [short trials and downloads](../../../../../../../../../docs/REBUILD_CALIBRATION.md).
Compare commands with measured speed, pose, current and the physical result.
The shared [team strategy](../../../../../../../../../README.md) explains which
opportunities to protect when something goes wrong.
