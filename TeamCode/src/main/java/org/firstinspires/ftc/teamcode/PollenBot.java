/*   MIT License
 *   Copyright (c) [2026] [Base 10 Assets, LLC]
 *
 *   Permission is hereby granted, free of charge, to any person obtaining a copy
 *   of this software and associated documentation files (the "Software"), to deal
 *   in the Software without restriction, including without limitation the rights
 *   to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *   copies of the Software, and to permit persons to whom the Software is
 *   furnished to do so, subject to the following conditions:

 *   The above copyright notice and this permission notice shall be included in all
 *   copies or substantial portions of the Software.

 *   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *   IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *   FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *   AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *   LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *   OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 *   SOFTWARE.
 */

package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.pollen.*;

/** Start at loop(). Each pass reads the robot, handles one driver's controls and records the result. */
@TeleOp(name = "PollenBot", group = "1 Match")
//@Disabled
public class PollenBot extends OpMode {

    private final ElapsedTime clock = new ElapsedTime();
    private final DcMotor[] wheels = new DcMotor[4];
    private PollenDriverMechanisms motors;
    private PollenDriverAim aim;
    private PollenDriverLog log;
    private final PollenShotLog shots = new PollenShotLog();
    private static PollenTeleOpTuning.Snapshot remembered;
    private PollenTeleOpTuning tuning;
    private double armPosition;
    private boolean drainerDown;
    private boolean aWasPressed, squareWasPressed, upWasPressed, downWasPressed;
    private String drainerButton = "";

    // Calibration Hive Aim uses this same loop with a different D-pad job.
    protected boolean aimCalibration() { return false; }

    @Override public void init() {
        for (int i = 0; i < wheels.length; i++) wheels[i] = PollenHiveHardware.wheel(hardwareMap, i);
        motors = new PollenDriverMechanisms(hardwareMap, clock, remembered, true);
        tuning = motors.tuning;
        log = new PollenDriverLog(this, clock, motors);
        aim = new PollenDriverAim(hardwareMap, clock, tuning, log, aimCalibration());
        telemetry.addData("Status", "Initialized");
    }

    @Override public void init_loop() {
        remembered = motors.edit(gamepad1);
        telemetry.addData("Build", PollenConfig.BUILD);
        PollenTeleOpMenu.show(telemetry, tuning);
        telemetry.addData("Drainer clearance", "%.3f", tuning.arm().clear());
        aim.showInit(telemetry);
        log.showInit(telemetry);
    }

    @Override public void start() {
        motors.start();
        aim.start(gamepad1);
        aim.updatePose();
        log.start(aim, aimCalibration());
        log.event("LAUNCHER", motors.sendPidf());
        armPosition = motors.arm.up();
        motors.drainer.setPosition(armPosition);
        // A button held through START must be released before it can toggle the arm.
        aWasPressed = gamepad1.a;
        squareWasPressed = gamepad1.square;
        upWasPressed = gamepad1.dpad_up;
        downWasPressed = gamepad1.dpad_down;
    }

    /**
     * Gamepad 1 after START
     *   Sticks drive and turn. Circle aims and optionally feeds. Turning cancels Circle.
     *   Cross toggles the drainer, Square raises it, D-pad up/down nudges it.
     *   R1 shoots, L1 clears a jam. R2 takes pollen in and L2 runs it out.
     *   D-pad right/left marks balls scored on the most recent volley.
     */
    @Override
    public void loop() {
        aim.readSensors();
        motors.readSpeed();

        double turn = aim.turn(gamepad1, motors.backOff);
        drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, turn);
        readDrainerButtons();
        launch();
        double sent = motors.moveArm(armPosition);
        log.watchDrainer(sent, drainerButton);
        drainerButton = "";
        motors.rollers(clock.seconds(), gamepad1, drainerDown);

        trackShots();
        if (!aimCalibration()) markScore();
        aim.updateLight(gamepad1);
        log.event("LAUNCHER", motors.sendPidf());
        log.readCurrent();
        showDriverFeedback(sent);
        log.record(telemetry);
    }

    @Override public void stop() {
        PollenHiveHardware.stopMotors(wheels);
        if (motors != null) motors.stop();
        if (aim != null) aim.stop();
        if (log != null) log.stop();
    }

    private void drive(double forward, double strafe, double turn) {
        double[] power = PollenFacing.mix(forward, strafe, turn);
        for (int i = 0; i < wheels.length; i++) {
            double command = power[i] * tuning.driveScale();
            wheels[i].setPower(command);
            log.sample.wheels[i] = command;
        }
    }

    // Cross toggles, Square raises, and D-pad up/down fine-tune the arm.
    private void readDrainerButtons() {
        // D-pad: nudge the position one STEP, only on the moment it is first pressed
        boolean upIsPressed = gamepad1.dpad_up;
        if (upIsPressed && !upWasPressed) {
            armPosition += tuning.drainerStep();
            drainerButton = "dpad_up";
        }
        upWasPressed = upIsPressed;

        boolean downIsPressed = gamepad1.dpad_down;
        if (downIsPressed && !downWasPressed) {
            armPosition -= tuning.drainerStep();
            drainerButton = "dpad_down";
        }
        downWasPressed = downIsPressed;

        // A button: toggle, but only on the moment it is first pressed
        boolean aIsPressed = gamepad1.a;
        if (aIsPressed && !aWasPressed) {
            drainerDown = !drainerDown;
            drainerButton = "x";
            armPosition = drainerDown ? tuning.drainerDownPosition() : tuning.drainerUpPosition();
        }
        aWasPressed = aIsPressed;

        // Square (v44): drainer UP, only on the moment it is first pressed. Cross still toggles. Raising
        // the drainer hands the intake back to the triggers and lets L1 unjam (L1 needs the drainer up).
        boolean squareIsPressed = gamepad1.square;
        if (squareIsPressed && !squareWasPressed) {
            drainerDown = false;
            armPosition = tuning.drainerUpPosition();
            drainerButton = "square";
        }
        squareWasPressed = squareIsPressed;

        // Keep the position inside the servo's 0.0 - 1.0 range
        armPosition = Math.max(0.0, Math.min(1.0, armPosition));

        drainerDown = tuning.drainerIsDown(armPosition, drainerDown);
    }

    /** R1 or L1 takes the launcher back from Circle. L1 always wins over R1. */
    private void launch() {
        double now = clock.seconds();
        PollenCircleShot circle = aim.circleShot;
        if (circle.active() && (gamepad1.right_bumper || gamepad1.left_bumper))
            log.event("AIM", circle.cancel(now, gamepad1.right_bumper ? "driver_r1" : "driver_l1"));
        if (circle.active() && !motors.backOff.active(now))
            log.event("AIM", circle.tick(now, motors.measured));
        log.event("LAUNCHER", motors.launch(now, gamepad1, drainerDown, circle));
    }

    // Count each volley when feeding starts. A canceled aim may never become a volley.
    private void trackShots() {
        boolean starting = motors.feeding && !motors.watch.feeding();
        String volley = motors.volley();
        if (starting) {
            PollenCircleShot circle = aim.circleShot;
            PollenDriverAim.ShotDistance d = circle.active()
                    ? new PollenDriverAim.ShotDistance(circle.distanceIn(), circle.distanceSource())
                    : aim.shotDistance(clock.seconds());
            PollenDriverPose pose = aim.pose;
            log.event("SHOT", shots.start(circle.active() ? "circle" : "r1", d.inches, d.source,
                    motors.target, pose.x, pose.y, Math.toDegrees(pose.heading), motors.batteryVolts));
        }
        if (volley != null) {
            log.event("LAUNCHER", volley);
            log.event("SHOT", shots.end(motors.watch.lastFeedSeconds(), motors.watch.dips(), motors.watch.lastMinPct()));
        }
    }

    // In Calibration Hive Aim the same buttons select the aiming source instead.
    private void markScore() {
        String result = shots.buttons(gamepad1.dpad_right, gamepad1.dpad_left);
        if (result != null) {
            log.event("SHOT", result);
            if (shots.scored() <= 0) gamepad1.rumble(400);
            else gamepad1.rumbleBlips(shots.scored());
        }
    }

    private void showDriverFeedback(double sent) {
        PollenTeleOpRecorder.Sample sample = log.sample;
        telemetry.addData("Motors", "left (%.2f), right (%.2f)", sample.wheels[0], sample.wheels[1]);
        motors.show(telemetry, gamepad1, aim.circleShot.active());
        telemetry.addData("Drainer", "%s (%.3f)", drainerDown ? "DOWN - intake ON"
                : motors.target > 0 ? "PARTLY DOWN to shoot" : "UP", sent);
        telemetry.addData("Servo current", log.servoWatch.screen());
        telemetry.addData("Drive power", "%.0f%%", tuning.driveScale() * 100);
        telemetry.addData("Shots", shots.screen());
        telemetry.addData("Amps intake / agitator / launcher", "%.1f / %.1f / %.1f",
                sample.intakeAmps, sample.agitatorAmps, sample.launcherAmps);
        aim.show(telemetry);
    }

    // Earlier intake hardware, kept for reference.
    private CRServo leftIntakeServo = null;
    private CRServo rightIntakeServo = null;

//        leftIntakeServo = hardwareMap.get(CRServo.class, "leftIntakeServo");
//        rightIntakeServo = hardwareMap.get(CRServo.class, "rightIntakeServo");

        /*
         * set Feeders to an initial value to initialize the servo controller
         */
//        leftIntakeServo.setPower(0);
//        rightIntakeServo.setPower(0);

        /*
         * Much like our drivetrain motors, we set the right intake servo to reverse so that both
         * servos work to pull elements into the intake.
         */
//        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);

//        leftIntakeServo.setPower(intakePower);
//        rightIntakeServo.setPower(intakePower);
}
