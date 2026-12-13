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
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;



import org.firstinspires.ftc.teamcode.pollen.PollenAgitatorBackOff;
import org.firstinspires.ftc.teamcode.pollen.PollenConfig;
import org.firstinspires.ftc.teamcode.pollen.PollenTeleOpMenu;
import org.firstinspires.ftc.teamcode.pollen.PollenCalibrationLog;
import org.firstinspires.ftc.teamcode.pollen.PollenManualLauncher;
import org.firstinspires.ftc.teamcode.pollen.PollenDrainerHold;
import org.firstinspires.ftc.teamcode.pollen.PollenDrainer;

import org.firstinspires.ftc.teamcode.pollen.PollenFlywheelBrake;
import org.firstinspires.ftc.teamcode.pollen.PollenHiveHardware;
import org.firstinspires.ftc.teamcode.pollen.PollenLauncherPidf;
import org.firstinspires.ftc.teamcode.pollen.PollenLauncherWatch;
import org.firstinspires.ftc.teamcode.pollen.PollenTeleOpTuning;


/** Stationary practice with the same R1, L1 and trigger rules as PollenBot.
 * Keep the arm raised except for shot clearance. The wheels are never mapped.
 * Release R1 between trials to record each volley in the stopped download.
 */

@TeleOp(name = "Calibration Launcher", group = "4 Calibration")
//@Disabled
public class LauncherTestOpMode extends OpMode {

    // Declare OpMode members.
    private DcMotorEx launcher = null;
    private DcMotor intake = null;
    private DcMotor agitator = null;
    private PollenDrainer arm;
    private Servo drainer = null;
    private final PollenFlywheelBrake flywheelBrake = new PollenFlywheelBrake(); // v68, as in the TeleOp


    private final PollenCalibrationLog log = new PollenCalibrationLog();
    private double nextSample;
    // The launcher's MEASURED speed in ticks per second, read ONCE in each loop.
    private double launcherMeasuredVelocity;
    private boolean reversing = false;
    private final PollenManualLauncher manual = new PollenManualLauncher();
    private boolean launching = false;
    private boolean feeding = false;   // latched on until R1 is released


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

        agitator = PollenHiveHardware.agitator(hardwareMap);
        intake = PollenHiveHardware.intake(hardwareMap);
        launcher = PollenHiveHardware.launcher(hardwareMap);
        arm = PollenDrainerHold.load();
        drainer = hardwareMap.tryGet(Servo.class, PollenDrainerHold.SERVO_NAME);
        tuning = new PollenTeleOpTuning(PollenConfig.TELEOP_LAUNCHER_TARGET_VELOCITY, PollenConfig.LAUNCHER_SPINUP_SECONDS,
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
        telemetry.addData("Drainer", arm);
        telemetry.addData("Build", PollenConfig.BUILD);
        telemetry.addData("Mode", "Calibration Launcher: launcher, intake and agitator only. The wheels stay off.");
        PollenTeleOpMenu.show(telemetry, tuning);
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
        log.start("launcher", "build", "t_s", "target_tps", "measured_tps", "feeding", "intake",
                "agitator", "amps", "battery_v", "p", "f", "result");
        log.sample(0, PollenConfig.BUILD, 0.0, 0.0, Double.NaN, false, 0.0, 0.0, Double.NaN,
                batteryVolts, pidf.p(), pidf.sentF(), "START target=" + tuning.launcherVelocity()
                + " spinup_s=" + tuning.spinupSeconds() + " intake_agitator=" + tuning.intakeAgitatorPower()
                + " feed=" + tuning.agitatorPower() + " backoff_s=" + tuning.backOffSeconds()
                + " " + pidf.describe() + " arm=" + arm);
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
        launcherMeasuredVelocity = PollenHiveHardware.velocity(launcher);
        readBattery();
        sendPidf();


        launch();
        double now = runTimer.seconds();
        double trigger = PollenTeleOpTuning.triggerPower(
                gamepad1.right_trigger, gamepad1.left_trigger, gamepad1.left_bumper);
        double intakePower = tuning.intakePower(trigger, false, feeding, PollenConfig.INTAKE_FEED_BOOST);
        double agitatorPower = feeding ? tuning.agitatorPower() : tuning.agitatorNotFeeding(
                trigger, false, reversing, launcherTargetNow, launcherMeasuredVelocity);
        agitatorPower = backOff.agitator(now, agitatorPower);
        agitator.setPower(agitatorPower);
        intake.setPower(intakePower);

        // Spin-up time and per-ball dips (one robot-log line per volley), and the launcher's current.
        String volley = watch.tick(runTimer.seconds(), launcherTargetNow, launcherMeasuredVelocity, feeding);
        if (volley != null) RobotLog.ii("PollenLauncher", "%s battery_v=%.2f", volley, batteryVolts);
        launcherAmps = PollenHiveHardware.launcherCurrent(launcher);
        if (volley != null || now >= nextSample) {
            nextSample = now + .05;
            log.sample(now, PollenConfig.BUILD, now, launcherTargetNow, launcherMeasuredVelocity, feeding,
                    intakePower, agitatorPower, launcherAmps, batteryVolts, pidf.p(), pidf.sentF(),
                    volley == null ? "" : volley);
        }
        telemetry.addData("Recording", log.status());

        /*
         * Show what is happening on the Driver Station via telemetry.
         */
        telemetry.addData("Triggers", "left (%.2f), right (%.2f)", gamepad1.left_trigger, gamepad1.right_trigger);
        telemetry.addData("Launcher target / measured", "%.0f / %.0f ticks/s%s",
                launcherTargetNow, launcherMeasuredVelocity,
                launching && launcherMeasuredVelocity < 50 ? "  (measured ~0: check launcher encoder cable)" : "");
        telemetry.addData("Up to speed at", "%.0f ticks/s", tuning.launcherReadyVelocity());
        telemetry.addData("Feed", reversing ? "REVERSING launcher (L1) - no feed"
                : !launching ? "off (hold R1; L1 = reverse to clear a jam)"
                : feeding ? String.format("FEEDING (started at %.1f s: %s)", manual.feedStartedAt, manual.feedStartedBy)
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
        log.close();
    }


    private void launch() {
        double now = runTimer.seconds();
        manual.update(now, gamepad1.right_bumper, gamepad1.left_bumper, false,
                launcherMeasuredVelocity, tuning, backOff);
        reversing = manual.reversing;
        launching = manual.launching;
        feeding = manual.feeding;
        launcherTargetNow = manual.target;
        PollenHiveHardware.driveLauncher(launcher, launcherTargetNow,
                flywheelBrake.power(now, launcherTargetNow, launcherMeasuredVelocity));
        String braked = flywheelBrake.note();
        if (braked != null) RobotLog.ii("PollenLauncher", "%s", braked);
        if (drainer != null) drainer.setPosition(arm.position(arm.up(), launcherTargetNow > 0));
    }
}
