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

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import org.firstinspires.ftc.teamcode.pollen.PollenAgitatorBackOff;
import org.firstinspires.ftc.teamcode.pollen.PollenConfig;
import org.firstinspires.ftc.teamcode.pollen.PollenDrainerHold;
import org.firstinspires.ftc.teamcode.pollen.PollenFlywheelBrake;
import org.firstinspires.ftc.teamcode.pollen.PollenHiveHardware;
import org.firstinspires.ftc.teamcode.pollen.PollenLauncherPidf;
import org.firstinspires.ftc.teamcode.pollen.PollenLauncherWatch;
import org.firstinspires.ftc.teamcode.pollen.PollenTeleOpTuning;

/*
 * LauncherTest runs PollenBot's launcher, intake and agitator on their own, with the wheels off,
 * so the robot can sit on a table or a stand while you test a shot.
 *
 * It launches EXACTLY like PollenBot TeleOp (BioBuzzStarterbotOpMode) and like the autonomous
 * shot:
 *   - the same launcher speed, spin-up time and agitator power, from pollen/PollenConfig.java,
 *     with the same INIT menu as the TeleOp to change them;
 *   - the same feed rule, from pollen/PollenFeedRule.java: start feeding when the launcher is up
 *     to speed, or when the spin-up time is over, whichever happens first;
 *   - the same buttons: hold R1 to launch, hold L1 to run the launcher backwards and clear a
 *     jam, right trigger = intake in, left trigger = intake out.
 *
 * If you change launch() here or in the TeleOp, change the other one the same way.
 *
 * PIDF TUNING: the INIT menu also has the agitator back-off, launcher P and F, and "F follows
 * battery" (the same rows as the TeleOp). After every volley the screen shows how long the
 * spin-up took and how far and how long the wheel dipped per ball (pollen/PollenLauncherWatch),
 * and the robot log gets a "PollenLauncher VOLLEY" line. Procedure: docs/POLLEN_ROBOT_BEHAVIOR.md.
 */

@TeleOp(name = "Calibration Launcher", group = "4 Calibration")
//@Disabled
public class LauncherTestOpMode extends OpMode {

    // Declare OpMode members.
    private DcMotorEx launcher = null;
    private DcMotor intake = null;
    private DcMotor agitator = null;
    private Servo drainer = null;
    private final PollenFlywheelBrake flywheelBrake = new PollenFlywheelBrake(); // v68, as in the TeleOp

    /*
     * The same numbers as PollenBot TeleOp, from the same place (pollen/PollenConfig.java).
     * Speeds are in encoder ticks per second: 28 ticks per turn, so 1180 ticks/s is 2529 RPM.
     */
    public final int LAUNCHER_TARGET_VELOCITY = PollenConfig.TELEOP_LAUNCHER_TARGET_VELOCITY; // 1100 (v69)
    public final double LAUNCHER_SPINUP_SECONDS = PollenConfig.LAUNCHER_SPINUP_SECONDS; // 3 s
    public final int LAUNCHER_REVERSE_VELOCITY = PollenConfig.LAUNCHER_REVERSE_VELOCITY; // 140 = 300 RPM
    public final double INTAKE_FEED_BOOST = PollenConfig.INTAKE_FEED_BOOST; // 0.5

    // Create a variable to set to the intake.
    double intakePower;
    // The launcher's MEASURED speed in ticks per second, read ONCE in each loop.
    double launcherMeasuredVelocity;
    private boolean reversing = false;
    private final ElapsedTime launchTimer = new ElapsedTime();
    private boolean launching = false;
    private boolean feeding = false;   // latched on until R1 is released
    private String feedStartedBy = "";
    private double feedStartedAt = 0;

    /*
     * The same INIT menu as the TeleOp. LauncherTest keeps its own remembered settings, so a
     * speed you try here does not change the TeleOp until you enter it there too.
     */
    private static PollenTeleOpTuning.Snapshot remembered;
    private PollenTeleOpTuning tuning;

    private final PollenLauncherWatch watch = new PollenLauncherWatch();
    private PollenLauncherPidf pidf;
    private PollenAgitatorBackOff backOff;
    private final ElapsedTime runTimer = new ElapsedTime();
    private double batteryVolts = Double.NaN, batteryReadAt = Double.NEGATIVE_INFINITY;
    private double launcherAmps = Double.NaN, launcherTargetNow;

    /*
     * Code to run ONCE when the driver hits INIT
     */
    @Override
    public void init() {

        /*
         * Initialize the hardware variables. Note that the strings used here as parameters
         * to 'get' must correspond to the names assigned during the robot configuration
         * step.
         */
        agitator = hardwareMap.get(DcMotor.class, "agitator");
        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "pollenLauncher");
        drainer = hardwareMap.tryGet(Servo.class, PollenDrainerHold.SERVO_NAME);

        agitator.setDirection(DcMotor.Direction.REVERSE);
        launcher.setDirection(DcMotor.Direction.REVERSE);

        /*
         * Setting zeroPowerBehavior to BRAKE enables a "brake mode". This causes the motor to
         * slow down much faster when it is coasting.
         */
        agitator.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);

        /*
         * Here we set our launcher to the RUN_USING_ENCODER runmode.
         * If you notice that you have no control over the velocity of the motor, it just jumps
         * right to a number much higher than your set point, make sure that your encoders are plugged
         * into the port right beside the motor itself. And that the motors polarity is consistent
         * through any wiring.
         */

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // The shared launcher gains (pollen/PollenLauncherPidf.java); START sends the INIT rows' P and F.
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(
                PollenLauncherPidf.P, PollenLauncherPidf.I, PollenLauncherPidf.D, PollenLauncherPidf.F));

        tuning = new PollenTeleOpTuning(LAUNCHER_TARGET_VELOCITY, LAUNCHER_SPINUP_SECONDS,
                PollenConfig.AGITATOR_FEED_POWER, remembered);

        /*
         * Tell the driver that initialization is complete.
         */
        telemetry.addData("Status", "Initialized");
    }

    /*
     * Code to run REPEATEDLY after the driver hits INIT, but before they hit START
     */
    @Override
    public void init_loop() {
        tuning.update(gamepad1.dpad_up, gamepad1.dpad_down, gamepad1.dpad_left, gamepad1.dpad_right,
                gamepad1.triangle);
        remembered = tuning.snapshot();
        telemetry.addData("Build", PollenConfig.BUILD);
        telemetry.addData("Mode", "Calibration Launcher: launcher, intake and agitator only. The wheels stay off.");
        telemetry.addData(marker(PollenTeleOpTuning.Row.LAUNCHER) + "Launcher ticks/s", "%.0f (default %d)",
                tuning.launcherVelocity(), LAUNCHER_TARGET_VELOCITY);
        telemetry.addData(marker(PollenTeleOpTuning.Row.SPINUP) + "Spin-up before feed", "%.1f s (default %.1f s)",
                tuning.spinupSeconds(), LAUNCHER_SPINUP_SECONDS);
        telemetry.addData(marker(PollenTeleOpTuning.Row.AGITATOR) + "Agitator power while feeding", "%.2f (default %.2f)",
                tuning.agitatorPower(), PollenConfig.AGITATOR_FEED_POWER);
        telemetry.addData(marker(PollenTeleOpTuning.Row.BACKOFF) + "Agitator back-off at spin-up", "%.2f s (default 0 = off)",
                tuning.backOffSeconds());
        telemetry.addData(marker(PollenTeleOpTuning.Row.LAUNCHER_P) + "Launcher P", "%.0f (default %.0f)",
                tuning.launcherP(), PollenLauncherPidf.P);
        telemetry.addData(marker(PollenTeleOpTuning.Row.LAUNCHER_F) + "Launcher F", "%.1f (default %.1f)",
                tuning.launcherF(), PollenLauncherPidf.F);
        telemetry.addData(marker(PollenTeleOpTuning.Row.F_COMP) + "Launcher F follows battery", "%s (default OFF; RIGHT = on)",
                tuning.fBatteryComp() ? "ON" : "OFF");
        // The menu is the TeleOp's, so it has a drive power row too. Nothing here uses it.
        telemetry.addData(marker(PollenTeleOpTuning.Row.DRIVE) + "Drive power", "not used in Calibration Launcher");
        telemetry.addData("Settings", tuning.isDefault() ? "DEFAULTS" : "CHANGED - check before START");
        telemetry.addData("Controls", "D-pad UP/DOWN selects; LEFT/RIGHT edits; Triangle = defaults");
    }

    private String marker(PollenTeleOpTuning.Row row) {
        return tuning.selected() == row ? "> " : "  ";
    }

    /*
     * Code to run ONCE when the driver hits START
     */
    @Override
    public void start() {
        tuning.lock();
        runTimer.reset();
        pidf = tuning.launcherPidf();
        backOff = tuning.backOff();
        readBattery();
        sendPidf();
        RobotLog.ii("PollenLauncher", "START build=%s launcher=%.0f spinup=%.1f agitator=%.2f backoff_s=%.2f %s battery_v=%.2f",
                PollenConfig.BUILD, tuning.launcherVelocity(), tuning.spinupSeconds(), tuning.agitatorPower(),
                tuning.backOffSeconds(), pidf.describe(), batteryVolts);
    }

    /* Battery once a second (each reading is a message to the hub): lowest of the hubs. */
    private void readBattery() {
        if (runTimer.seconds() - batteryReadAt < 1) return;
        batteryReadAt = runTimer.seconds();
        double volts = Double.NaN;
        try {
            for (VoltageSensor sensor : hardwareMap.voltageSensor) {
                double v = sensor.getVoltage();
                if (v > 0 && (Double.isNaN(volts) || v < volts)) volts = v;
            }
        } catch (RuntimeException ignored) { }
        batteryVolts = volts;
    }

    /* Launcher P and F: at START, then only when the battery correction moves F. */
    private void sendPidf() {
        double f = pidf.send(runTimer.seconds(), batteryVolts);
        if (Double.isNaN(f)) return;
        try {
            launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(pidf.p(), PollenLauncherPidf.I, PollenLauncherPidf.D, f));
            RobotLog.ii("PollenLauncher", "PIDF p=%.1f f=%.2f battery_v=%.2f", pidf.p(), f, batteryVolts);
        } catch (RuntimeException ex) {
            RobotLog.ii("PollenLauncher", "PIDF_FAILED %s", ex.toString());
        }
    }

    /*
     * Code to run REPEATEDLY after the driver hits START but before they hit STOP
     */
    @Override
    public void loop() {
        // Read the launcher's speed sensor (its encoder) once for this loop.
        launcherMeasuredVelocity = launcher.getVelocity();
        readBattery();
        sendPidf();

        /*
         * Set the intake power variable to equal the right trigger, minus the left trigger.
         * Each trigger outputs a signal from 0-1, with 0 as fully released, and 1 fully depressed.
         * We use this technique (creating a variable, and setting it to our control inputs) to
         * allow us to avoid setting the same motors/servos power more than once per loop. That can
         * create erratic behavior.
         */
        intakePower = gamepad1.right_trigger - gamepad1.left_trigger;

        launch();

        // While L1 reverses the launcher, nothing may feed forward: a ball pushed into a wheel
        // spinning backwards jams again. The left trigger can still run the intake backwards.
        if (reversing) intakePower = Math.min(intakePower, 0);

        // R1 plus a full trigger would ask for 1.5; keep commands in the motors' -1..1 range.
        intakePower = Math.max(-1, Math.min(1, intakePower));
        // While feeding the launcher, the agitator runs at its own (full by default) power;
        // otherwise it follows the triggers.
        double agitatorPower = backOff.agitator(runTimer.seconds(), feeding ? tuning.agitatorPower() : intakePower);
        agitator.setPower(agitatorPower);
        intake.setPower(intakePower);

        // Spin-up time and per-ball dips (one robot-log line per volley), and the launcher's current.
        String volley = watch.tick(runTimer.seconds(), launcherTargetNow, launcherMeasuredVelocity, feeding);
        if (volley != null) RobotLog.ii("PollenLauncher", "%s battery_v=%.2f", volley, batteryVolts);
        try { launcherAmps = launcher.getCurrent(CurrentUnit.AMPS); } catch (RuntimeException ex) { launcherAmps = Double.NaN; }

        /*
         * Show what is happening on the Driver Station via telemetry.
         */
        telemetry.addData("Triggers", "left (%.2f), right (%.2f)", gamepad1.left_trigger, gamepad1.right_trigger);
        telemetry.addData("Launcher target / measured", "%.0f / %.0f ticks/s%s",
                tuning.launcherVelocity(), launcherMeasuredVelocity,
                launching && launcherMeasuredVelocity < 50 ? "  (measured ~0: check launcher encoder cable)" : "");
        telemetry.addData("Up to speed at", "%.0f ticks/s", tuning.launcherReadyVelocity());
        telemetry.addData("Feed", reversing ? "REVERSING launcher (L1) - no feed"
                : !launching ? "off (hold R1; L1 = reverse to clear a jam)"
                : feeding ? String.format("FEEDING (started at %.1f s: %s)", feedStartedAt, feedStartedBy)
                : "spinning up");
        telemetry.addData("Intake / agitator command", "%.2f / %.2f%s",
                intakePower, agitatorPower, backOff.active(runTimer.seconds()) ? " (backing off)" : "");
        telemetry.addData("Launcher watch", watch.screen());
        telemetry.addData("Launcher P / F (sent) / battery", "%.0f / %.2f / %.2f V%s", pidf.p(), pidf.sentF(), batteryVolts,
                pidf.compensating() ? " (F follows battery)" : "");
        telemetry.addData("Launcher current", "%.1f A", launcherAmps);
    }

    /*
     * Code to run ONCE after the driver hits STOP
     */
    @Override
    public void stop() {
    }

    /*
     * The same as launch() in the TeleOp (BioBuzzStarterbotOpMode). Keep the two the same.
     */
    void launch() {
        /*
         * L1 clears a jam: the launcher runs backwards at 300 RPM while L1 is held. L1 wins over
         * R1, and nothing feeds while reversing. Let go of L1 and R1 works as normal (with a
         * fresh spin-up).
         */
        reversing = gamepad1.left_bumper;
        if (reversing) {
            launching = false;
            launcherTargetNow = -LAUNCHER_REVERSE_VELOCITY;
        } else if (gamepad1.right_bumper) {
            if (!launching) { // R1 just pressed: start the spin-up clock (and the back-off, if on)
                launchTimer.reset();
                backOff.start(runTimer.seconds());
            }
            launching = true;
            launcherTargetNow = tuning.launcherVelocity();
        } else {
            launching = false;
            launcherTargetNow = 0;
        }
        if (!launching) backOff.cancel();
        PollenHiveHardware.driveLauncher(launcher, launcherTargetNow,
                flywheelBrake.power(runTimer.seconds(), launcherTargetNow, launcherMeasuredVelocity));
        String braked = flywheelBrake.note();
        if (braked != null) RobotLog.ii("PollenLauncher", "%s", braked);
        if (drainer != null) drainer.setPosition(PollenTeleOpTuning.autoDrainer(launcherTargetNow > 0)); // v63

        /*
         * When do we start feeding balls into the launcher? Whichever happens FIRST:
         *   1. the encoder says the launcher is up to speed (96% of the target), or
         *   2. R1 has been held for the spin-up time (3 s), in case the encoder reading is wrong.
         * Once feeding starts, keep feeding until R1 is released. Each ball slows the wheel a
         * little, and we don't want that dip to switch the agitator off in the middle of a volley.
         */
        boolean upToSpeed = tuning.launcherIsUpToSpeed(launcherMeasuredVelocity);
        boolean spinUpTimeIsOver = tuning.spinUpTimeIsOver(launchTimer.seconds());
        if (!launching) {
            feeding = false;
        } else if (!feeding && !backOff.active(runTimer.seconds()) && (upToSpeed || spinUpTimeIsOver)) {
            feeding = true;
            feedStartedAt = launchTimer.seconds();
            feedStartedBy = upToSpeed ? "up to speed" : "spin-up timer";
        }
        if (feeding) {
            intakePower += INTAKE_FEED_BOOST;
        }
    }
}
