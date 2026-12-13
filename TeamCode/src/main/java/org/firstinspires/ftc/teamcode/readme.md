## TeamCode: what's in here

All of team 31452's robot code lives in this folder. New here? Start with
[docs/POLLEN_START_HERE.md](../../../../../../../../docs/POLLEN_START_HERE.md), and
[docs/ROBOT_CONNECTION.md](../../../../../../../../docs/ROBOT_CONNECTION.md) to set up your laptop.

### Live: PollenBot (this season's robot)

| Driver Hub name | File or folder | What it is |
| --- | --- | --- |
| **PollenBot** | [PollenBot.java](PollenBot.java) | Start with loop() |
| **Primary Flower Auto** and **Secondary Shooter - Angled** | [pollen/](pollen/README.md) | Two plans share the same controller |
| Calibration Odometry, Hive Camera, Drainer Servo | [Short trials](../../../../../../../../docs/REBUILD_CALIBRATION.md) | Check pose, cell and arm |
| Calibration Launcher, Primary and Secondary Shot Only, Flower Drain, Hive Aim | [pollen/](pollen/) and [LauncherTestOpMode.java](LauncherTestOpMode.java) | Isolate a mechanism or one part of a route |
| Calibration Pedro Pathing, Hive Pipeline Benchmark | [PedroLocalizationTest.java](PedroLocalizationTest.java) and [PollenHiveBenchmark.java](pollen/PollenHiveBenchmark.java) | Specialist diagnostics |

Computer tests for `pollen/` are in `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/pollen/`:
run `PollenTests` from Android Studio.

### Old: Lox (last season's DECODE robot)

`lox/` holds the code for Lox, kept so it still runs. `BioBuzzOpMode` and `MecanumOpMode` still
appear as **Legacy Lox Drive** and **Legacy Lox Mecanum** in the Driver Hub list; the rest is hidden or helper classes. It uses different motor names
(`flywheel`, `leftDrive`, ...), so it does not work on PollenBot. Don't add new code there.

### Adding an OpMode

The easiest way is to copy a sample and make it your own. The samples are in the
FtcRobotController module (Project view → `FtcRobotController/java/org.firstinspires.ftc.robotcontroller/external/samples`).
Copy one into this folder, change its `@TeleOp(name = ...)`, and remove its `@Disabled` line so
it shows up on the Driver Hub. Then open a pull request (see ROBOT_CONNECTION.md).

`Calibration Hive Pipeline Benchmark` / `PollenHiveBenchmark` (TeleOp list, like `Calibration Hive Camera (No Motors)`, so the 30-second autonomous timer cannot stop it): no motors; automatically compare saved camera pipelines and log raw results. See `docs/POLLEN_HIVE_BENCHMARK.md`.
