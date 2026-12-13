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

import com.qualcomm.robotcore.hardware.*;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pollen.*;

/** Shared motor commands for PollenBot and the stationary launcher trial. */
final class PollenDriverMechanisms {
    final DcMotor intake, agitator;
    final DcMotorEx launcher;
    final Servo drainer;
    final PollenTeleOpTuning tuning;
    final PollenManualLauncher manual = new PollenManualLauncher();
    final PollenFlywheelBrake brake = new PollenFlywheelBrake();
    final PollenLauncherWatch watch = new PollenLauncherWatch();
    private final boolean driving;
    private final HardwareMap hardwareMap;
    private final ElapsedTime clock;
    private double batteryReadAt = Double.NEGATIVE_INFINITY;
    double batteryVolts = Double.NaN;
    PollenDrainer arm;
    PollenLauncherPidf pidf;
    PollenAgitatorBackOff backOff;
    double measured, target, intakePower, agitatorPower;
    boolean feeding;

    PollenDriverMechanisms(HardwareMap hardwareMap, ElapsedTime clock,
            PollenTeleOpTuning.Snapshot remembered, boolean driving) {
        this.hardwareMap = hardwareMap;
        this.clock = clock;
        this.driving = driving;
        agitator = PollenHiveHardware.agitator(hardwareMap);
        intake = PollenHiveHardware.intake(hardwareMap);
        launcher = PollenHiveHardware.launcher(hardwareMap);
        drainer = driving ? hardwareMap.get(Servo.class, PollenDrainerHold.SERVO_NAME)
                : hardwareMap.tryGet(Servo.class, PollenDrainerHold.SERVO_NAME);
        arm = PollenDrainerHold.load();
        tuning = new PollenTeleOpTuning(remembered, driving);
        if (driving) tuning.useArm(arm);
    }

    PollenTeleOpTuning.Snapshot edit(Gamepad pad) {
        tuning.update(pad.dpad_up, pad.dpad_down, pad.dpad_left, pad.dpad_right, pad.triangle);
        return tuning.snapshot();
    }

    void start() {
        tuning.lock();
        clock.reset();
        readBattery();
        pidf = tuning.launcherPidf();
        backOff = tuning.backOff();
        if (drainer != null && driving) arm = tuning.arm();
    }

    void stop() {
        PollenHiveHardware.stopMotors(launcher, agitator, intake);
    }

    void readSpeed() {
        readBattery();
        measured = PollenHiveHardware.velocity(launcher);
    }

    // One battery read per second, even if several events occur in this loop.
    private void readBattery() {
        if (clock.seconds() - batteryReadAt < 1) return;
        batteryReadAt = clock.seconds();
        batteryVolts = Double.NaN;
        try {
            for (VoltageSensor sensor : hardwareMap.voltageSensor) {
                double v = sensor.getVoltage();
                if (v > 0 && (Double.isNaN(batteryVolts) || v < batteryVolts)) batteryVolts = v;
            }
        } catch (RuntimeException ignored) {
            if (driving) batteryVolts = Double.NaN;
        }
    }

    String sendPidf() {
        double f = pidf.send(clock.seconds(), batteryVolts);
        if (Double.isNaN(f)) return null;
        try {
            PollenHiveHardware.sendGains(launcher, pidf.p(), f);
            if (driving && !pidf.compensating()) return null;
            return String.format(java.util.Locale.US, "PIDF p=%.1f f=%.2f battery_v=%.2f", pidf.p(), f, batteryVolts);
        } catch (RuntimeException ex) {
            return "PIDF_FAILED " + (driving ? ex.toString().replace(' ', '_') : ex.toString());
        }
    }

    /** R1 and L1 have already taken control back from Circle when either is pressed. */
    String launch(double now, Gamepad pad, boolean down, PollenCircleShot circle) {
        boolean automatic = circle != null && circle.active();
        if (automatic) {
            manual.reset();
            target = circle.launcherTarget();
        } else {
            manual.update(now, pad.right_bumper, pad.left_bumper, down, measured, tuning, backOff);
            target = manual.target;
        }
        PollenHiveHardware.driveLauncher(launcher, target, brake.power(now, target, measured));
        if (automatic && circle.feeding() && !feeding) pad.rumble(100);
        feeding = automatic ? circle.feeding() : manual.feeding;
        return automatic ? null : brake.note();
    }

    double moveArm(double requested) {
        double command = arm.position(requested, target > 0);
        if (drainer != null) drainer.setPosition(command);
        return command;
    }

    void rollers(double now, Gamepad pad, boolean down) {
        double trigger = PollenTeleOpTuning.triggerPower(pad.right_trigger, pad.left_trigger, pad.left_bumper);
        intakePower = tuning.intakePower(trigger, down, feeding, PollenConfig.INTAKE_FEED_BOOST);
        double normal = feeding ? tuning.agitatorPower()
                : tuning.agitatorNotFeeding(trigger, down, pad.left_bumper, target, measured);
        agitatorPower = backOff.agitator(now, normal);
        agitator.setPower(agitatorPower);
        intake.setPower(intakePower);
    }

    String volley() {
        return watch.tick(clock.seconds(), target, measured, feeding);
    }

    String feedStatus(boolean circle, boolean l1) {
        if (manual.reversing) return "REVERSING launcher (L1) - no feed";
        if (circle) return feeding ? "FEEDING (Circle shot)" : "Circle shot: spinning up";
        if (l1) return "Raise drainer (Square) to unjam with L1";
        if (brake.braking()) return "BRAKING the flywheel to a stop";
        if (!manual.launching) return "off (hold R1; L1 = reverse to clear a jam)";
        if (!feeding) return "spinning up";
        return String.format("FEEDING (started at %.1f s: %s)", manual.feedStartedAt, manual.feedStartedBy);
    }

    void show(Telemetry telemetry, Gamepad pad, boolean circle) {
        telemetry.addData("Triggers", "left (%.2f), right (%.2f)", pad.left_trigger, pad.right_trigger);
        telemetry.addData("Launcher target / measured", "%.0f / %.0f ticks/s%s", target, measured,
                target > 0 && measured < 50 ? "  (measured ~0: check launcher encoder cable)" : "");
        telemetry.addData("Feed", feedStatus(circle, pad.left_bumper));
        telemetry.addData("Intake / agitator command", "%.2f / %.2f%s", intakePower, agitatorPower,
                backOff.active(clock.seconds()) ? " (backing off)" : "");
        telemetry.addData("Launcher", watch.screen());
    }
}
