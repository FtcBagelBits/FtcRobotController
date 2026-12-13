package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.pollen.PollenConfig;
import org.firstinspires.ftc.teamcode.pollen.PollenDrainer;
import org.firstinspires.ftc.teamcode.pollen.PollenHiveStore;
import org.firstinspires.ftc.teamcode.pollen.PollenDrainerHold;
import org.firstinspires.ftc.teamcode.pollen.PollenCalibrationLog;
import org.firstinspires.ftc.teamcode.pollen.PollenServoCurrent;
import org.firstinspires.ftc.teamcode.pollen.PollenServoWatch;
import org.firstinspires.ftc.teamcode.pollen.PollenTeleOpTuning;

/*
 * PollenDrainerTest
 *
 * Moves one servo between an UP position and a DOWN position.
 *
 * Controls (gamepad 1):
 *   D-pad UP    -> move up by STEP (one press = one step)
 *   D-pad DOWN  -> move down by STEP (one press = one step)
 *   A button    -> toggle between UP and DOWN (one press = one switch)
 *
 * Setup:
 *   In the Driver Station robot configuration, name the servo "pollenDrainer"
 *   (or change SERVO_NAME below to match your config).
 *
 * How servo positions work:
 *   A servo position is a number from 0.0 to 1.0.
 *   0.0 is one end of the servo's travel, 1.0 is the other end.
 *   During INIT, select a row with D-pad UP/DOWN and edit with LEFT/RIGHT.
 *   Up/down positions change by 0.01; step changes by 0.002. Triangle resets
 *   defaults (0.45 up, 0.02 down, 0.01 step). START applies the up position.
 */
@TeleOp(name = "Calibration Drainer Servo", group = "4 Calibration")
public class PollenDrainerTest extends OpMode {

    // ---- Things you will probably want to tune ----
    private final PollenCalibrationLog log = new PollenCalibrationLog();
    private PollenDrainer arm;
    private String profile;
    private boolean square;
    private PollenTeleOpTuning tuning;

    private Servo armServo;
    // v64: the hub's servo current is the only sign that a servo is connected and working.
    private PollenServoCurrent servoCurrent;
    private final PollenServoWatch watch = new PollenServoWatch();
    private String readback = ""; // v66: asked from the hub twice a second
    private double readbackAt = Double.NEGATIVE_INFINITY;

    // Tracks where we told the servo to go
    private double armPosition;
    private boolean drainerDown;

    // Used so holding a button only acts once, not every loop
    private boolean aWasPressed = false;
    private boolean upWasPressed = false;
    private boolean downWasPressed = false;

    // 1. Runs once when the driver presses INIT
    @Override
    public void init() {
        // Connect to the servo using its configuration name
        armServo = hardwareMap.get(Servo.class, PollenDrainerHold.SERVO_NAME);
        servoCurrent = new PollenServoCurrent(hardwareMap);

        // If "up" goes the wrong way on your robot, uncomment this line:
        // armServo.setDirection(Servo.Direction.REVERSE);

        tuning = PollenTeleOpTuning.drainerOnly(null);
        arm = PollenDrainerHold.load();
        tuning.useArm(arm);
        profile = "Shared: " + arm;
        telemetry.addData("Status", "Ready - adjust drainer settings before PLAY");
    }

    @Override
    public void init_loop() {
        tuning.update(gamepad1.dpad_up, gamepad1.dpad_down, gamepad1.dpad_left, gamepad1.dpad_right,
                gamepad1.triangle);
        arm = tuning.arm();
        if (gamepad1.square && !square) {
            if (arm.up() == arm.down()) profile = "NOT SAVED. Up and down must differ.";
            else try {
                PollenHiveStore.save(PollenDrainer.PROFILE, arm.values);
                profile = "Saved for all Pollen modes: " + arm;
            } catch (Exception ex) { profile = "NOT SAVED: " + ex.getMessage(); }
        }
        square = gamepad1.square;
        telemetry.addData("Profile", profile);
        telemetry.addLine("START trials these values. Square in INIT saves up, down and clearance for ALL modes.");
        telemetry.addData("Build", PollenConfig.BUILD);
        telemetry.addData(marker(PollenTeleOpTuning.Row.DRAINER_UP) + "Drainer up position", "%.2f (+/- 0.01)", tuning.drainerUpPosition());
        telemetry.addData(marker(PollenTeleOpTuning.Row.DRAINER_DOWN) + "Drainer down position", "%.2f (+/- 0.01)", tuning.drainerDownPosition());
        telemetry.addData(marker(PollenTeleOpTuning.Row.DRAINER_CLEAR) + "Shot clearance", "%.0f%% = %.3f", arm.percent(), arm.clear());
        telemetry.addData(marker(PollenTeleOpTuning.Row.DRAINER_STEP) + "Drainer step", "%.3f (+/- 0.002)", tuning.drainerStep());
        telemetry.addData("Controls", "D-pad UP/DOWN selects; LEFT/RIGHT edits; Triangle = defaults");
        telemetry.addData("Settings", tuning.isDefault() ? "DEFAULTS" : "CHANGED - check before START");
    }

    private String marker(PollenTeleOpTuning.Row row) {
        return tuning.selected() == row ? "> " : "  ";
    }

    // 2. Runs once when the driver presses PLAY
    //    (Servos don't move during INIT unless we tell them to.)
    @Override
    public void start() {
        log.start("drainer", "build", "t_s", "position", "up", "down", "step", "current_ma", "hub", "result", "clear");
        tuning.lock();
        armPosition = tuning.drainerUpPosition();
        drainerDown = false;
        aWasPressed = gamepad1.a;
        upWasPressed = gamepad1.dpad_up;
        downWasPressed = gamepad1.dpad_down;
        armServo.setPosition(armPosition);
    }

    // 3. Main loop - runs over and over until STOP is pressed
    @Override
    public void loop() {

        // D-pad: nudge the position one STEP, only on the moment it is first pressed
        boolean upIsPressed = gamepad1.dpad_up;
        if (upIsPressed && !upWasPressed) {
            armPosition += tuning.drainerStep();
        }
        upWasPressed = upIsPressed;

        boolean downIsPressed = gamepad1.dpad_down;
        if (downIsPressed && !downWasPressed) {
            armPosition -= tuning.drainerStep();
        }
        downWasPressed = downIsPressed;

        // A button: toggle, but only on the moment it is first pressed
        boolean aIsPressed = gamepad1.a;
        if (aIsPressed && !aWasPressed) {
            drainerDown = !drainerDown;
            armPosition = drainerDown ? tuning.drainerDownPosition() : tuning.drainerUpPosition();
        }
        aWasPressed = aIsPressed;

        if (gamepad1.circleWasPressed()) {
            drainerDown = false;
            armPosition = arm.clear();
        }

        // Keep the position inside the servo's 0.0 - 1.0 range
        armPosition = Math.max(0.0, Math.min(1.0, armPosition));

        drainerDown = tuning.drainerIsDown(armPosition, drainerDown);

        // Send the servo to the chosen position
        armServo.setPosition(armPosition);
        double now = getRuntime();
        boolean changed = watch.command(now, armPosition);
        if (changed) RobotLog.ii("PollenDrainer", "TEST command %.3f", armPosition);
        if (watch.wantsReading(now)) watch.reading(now, servoCurrent.milliamps());
        String result = watch.result(now);
        boolean poll = now - readbackAt >= .5 || result != null;
        if (poll) {
            readbackAt = now;
            readback = servoCurrent.readback(armServo.getPortNumber());
        }
        // Standard servo range: position 0 to 1 is 600 to 2400 us.
        String expected = String.format(java.util.Locale.US, "%.0f us", 600 + 1800 * armPosition);
        if (result != null) RobotLog.ii("PollenDrainer", "TEST servo current %s | hub: %s (expected %s)", result, readback, expected);

        if (poll || changed) log.sample(now, PollenConfig.BUILD, now, armPosition,
                tuning.drainerUpPosition(), tuning.drainerDownPosition(), tuning.drainerStep(),
                watch.milliamps(), poll ? readback : "", result == null ? "" : result, arm.clear());
        telemetry.addData("Recording", log.status());
        // Show what's happening on the Driver Station
        telemetry.addData("Toggle state", drainerDown ? "DOWN" : "UP");
        telemetry.addData("Commanded position", "%.2f", armServo.getPosition());
        telemetry.addData("Servo current", watch.screen());
        telemetry.addData("Hub says", "%s (expected %s)", readback, expected);
        telemetry.addLine("Cross toggles. Circle checks clearance. D-pad up/down to step.");
    }
    @Override public void stop() { log.close(); }
}
