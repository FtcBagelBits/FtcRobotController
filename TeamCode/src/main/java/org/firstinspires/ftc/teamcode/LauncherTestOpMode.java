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
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.teamcode.pollen.*;

/** Stationary practice with the same R1, L1 and trigger rules as PollenBot.
 * Keep the arm raised except for shot clearance. The wheels are never mapped.
 * Release R1 between trials to record each volley in the stopped download.
 */

@TeleOp(name = "Calibration Launcher", group = "4 Calibration")
//@Disabled
public class LauncherTestOpMode extends OpMode {

    private static PollenTeleOpTuning.Snapshot remembered;
    private final PollenCalibrationLog log = new PollenCalibrationLog();
    private final ElapsedTime runTimer = new ElapsedTime();
    private PollenDriverMechanisms motors;
    private double nextSample;

    @Override public void init() {
        motors = new PollenDriverMechanisms(hardwareMap, runTimer, remembered, false);
        telemetry.addData("Status", "Initialized");
    }

    @Override public void init_loop() {
        remembered = motors.edit(gamepad1);
        telemetry.addData("Drainer", motors.arm);
        telemetry.addData("Build", PollenConfig.BUILD);
        telemetry.addData("Mode", "Calibration Launcher: launcher, intake and agitator only. The wheels stay off.");
        PollenTeleOpMenu.show(telemetry, motors.tuning);
    }

    private void report(String event) {
        if (event != null) RobotLog.ii("PollenLauncher", "%s", event);
    }

    @Override public void start() {
        motors.start();
        report(motors.sendPidf());
        PollenTeleOpTuning tuning = motors.tuning;
        PollenLauncherPidf pidf = motors.pidf;
        double batteryVolts = motors.batteryVolts;
        log.start("launcher", "build", "t_s", "target_tps", "measured_tps", "feeding", "intake",
                "agitator", "amps", "battery_v", "p", "f", "result");
        log.sample(0, PollenConfig.BUILD, 0.0, 0.0, Double.NaN, false, 0.0, 0.0, Double.NaN,
                batteryVolts, pidf.p(), pidf.sentF(), "START target=" + tuning.launcherVelocity()
                + " spinup_s=" + tuning.spinupSeconds() + " intake_agitator=" + tuning.intakeAgitatorPower()
                + " feed=" + tuning.agitatorPower() + " backoff_s=" + tuning.backOffSeconds()
                + " " + pidf.describe() + " arm=" + motors.arm);
        RobotLog.ii("PollenLauncher", "START build=%s launcher=%.0f spinup=%.1f agitator=%.2f backoff_s=%.2f %s battery_v=%.2f",
                PollenConfig.BUILD, tuning.launcherVelocity(), tuning.spinupSeconds(), tuning.agitatorPower(),
                tuning.backOffSeconds(), pidf.describe(), batteryVolts);
    }

    @Override public void loop() {
        motors.readSpeed();
        report(motors.sendPidf());
        report(motors.launch(runTimer.seconds(), gamepad1, false, null));
        motors.moveArm(motors.arm.up());
        double now = runTimer.seconds();
        motors.rollers(now, gamepad1, false);

        String volley = motors.volley();
        double amps = PollenHiveHardware.launcherCurrent(motors.launcher);
        if (volley != null) RobotLog.ii("PollenLauncher", "%s battery_v=%.2f", volley, motors.batteryVolts);
        PollenLauncherPidf pidf = motors.pidf;
        if (volley != null || now >= nextSample) {
            nextSample = now + .05;
            log.sample(now, PollenConfig.BUILD, now, motors.target, motors.measured, motors.feeding,
                    motors.intakePower, motors.agitatorPower, amps, motors.batteryVolts,
                    pidf.p(), pidf.sentF(), volley == null ? "" : volley);
        }
        telemetry.addData("Recording", log.status());
        motors.show(telemetry, gamepad1, false);
        telemetry.addData("Up to speed at", "%.0f ticks/s", motors.tuning.launcherReadyVelocity());
        telemetry.addData("Launcher P / F (sent) / battery", "%.0f / %.2f / %.2f V%s",
                pidf.p(), pidf.sentF(), motors.batteryVolts, pidf.compensating() ? " (F follows battery)" : "");
        telemetry.addData("Launcher current", "%.1f A", amps);
    }

    @Override public void stop() {
        if (motors != null) motors.stop();
        log.close();
    }
}
