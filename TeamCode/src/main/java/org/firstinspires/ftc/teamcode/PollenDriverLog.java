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
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import com.qualcomm.robotcore.hardware.*;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pollen.*;

/** Take snapshots for the pure Java CSV recorder. Never issue a motor command here. */
final class PollenDriverLog {
    private final OpMode opMode;
    private final ElapsedTime runTimer;
    private final PollenDriverMechanisms motors;
    private PollenCircleShot circleShot;
    private final PollenServoCurrent servoCurrent;
    final PollenServoWatch servoWatch = new PollenServoWatch();
    /** Each current reading is a message to the hub (a few ms), so read one motor at a time. */
    private static final double CURRENT_READ_S = .05;
    private double currentReadAt = Double.NEGATIVE_INFINITY;
    private int currentNext;

    private PollenTeleOpRecorder recorder;
    final PollenTeleOpRecorder.Sample sample = new PollenTeleOpRecorder.Sample();
    private String storageLine = "", storageWarning = "", recordingProblem = "";

    PollenDriverLog(OpMode opMode, ElapsedTime clock, PollenDriverMechanisms motors) {
        this.opMode = opMode;
        this.runTimer = clock;
        this.motors = motors;
        servoCurrent = new PollenServoCurrent(opMode.hardwareMap);
        // How much room the Control Hub has for recordings. Read once: it looks through folders.
        try {
            PollenRunLog.Storage storage = PollenHiveStore.storage();
            storageLine = storage.line();
            storageWarning = storage.warning();
        } catch (Exception ex) {
            storageLine = "unknown (" + ex + ")";
        }

    }

    void showInit(Telemetry telemetry) {
        telemetry.addData("Recording", "check status after START");
        telemetry.addData("Hub storage", storageLine);
        if (!storageWarning.isEmpty()) telemetry.addData("STORAGE WARNING", storageWarning);
    }

    boolean started() { return recorder != null; }

    void stop() {
        if (recorder == null) return;
        try {
            recorder.stop(runTimer.seconds(), System.currentTimeMillis(), sample);
            RobotLog.ii("PollenTeleOp", "STOP t=%.1f rehearsals=%d", runTimer.seconds(), recorder.rehearsals());
        } catch (RuntimeException ignored) { }
    }

    void start(PollenDriverAim aim, boolean calibration) {
        circleShot = aim.circleShot;
        PollenTeleOpRecorder run = null;
        try {
            run = PollenTeleOpRecorder.open(PollenHiveStore.folder(), System.currentTimeMillis());
            fillSample();
            String settings = PollenTeleOpRecorder.settings(motors.tuning, sample, PollenHiveStore.installed(),
                    calibration, aim.odometry == null ? null : PollenOdometryHardware.appliedOffsets(),
                    storageLine, aim.camera != null, aim.alliance, aim.mount);
            run.start(System.currentTimeMillis(), settings, sample);
            recorder = run;
            RobotLog.ii("PollenTeleOp", "START %s recording=%s", settings, recorder.destination());
        } catch (RuntimeException ex) {
            if (run != null && recorder == null) run.close();
            recordingProblem = ex.toString();
        }
    }

    private void fillSample() {
        Gamepad gamepad1 = opMode.gamepad1;
        sample.stickForward = -gamepad1.left_stick_y;
        sample.stickStrafe = gamepad1.left_stick_x;
        sample.stickTurn = gamepad1.right_stick_x;
        sample.triggerIn = gamepad1.right_trigger;
        sample.triggerOut = gamepad1.left_trigger;
        sample.r1 = gamepad1.right_bumper;
        sample.l1 = gamepad1.left_bumper;
        sample.intake = motors.intakePower;
        sample.agitator = motors.agitatorPower;
        sample.launcherTarget = motors.target;
        sample.launcherMeasured = motors.measured;
        sample.launching = motors.manual.launching || circleShot.active();
        sample.feeding = motors.feeding;
        sample.reversing = motors.manual.reversing;
        sample.drainer(servoWatch);
        sample.batteryVolts = motors.batteryVolts;
    }

    void record(Telemetry telemetry) {
        if (recorder != null && recordingProblem.isEmpty()) {
            try {
                fillSample();
                recorder.loop(runTimer.seconds(), System.currentTimeMillis(), false, false, sample);
                telemetry.addData("Recording", recorder.recordingStatus());
                return;
            } catch (RuntimeException ex) {
                recordingProblem = ex.toString();
            }
        }
        telemetry.addData("Recording", "OFF: " + recordingProblem);
    }

    // Events are written immediately, even between the regular samples.
    void event(String kind, String event) {
        if (event == null) return;
        String tag = kind.equals("AIM") ? "PollenAim" : kind.equals("DRAINER") ? "PollenDrainer" : "Pollen" + kind;
        RobotLog.ii(tag, "%s", event);
        if (recorder == null || !recordingProblem.isEmpty()) return;
        try {
            // A drainer event is mid-loop, before intake power has been decided.
            if (kind.equals("DRAINER")) sample.drainer(servoWatch);
            else fillSample();
            recorder.event(runTimer.seconds(), System.currentTimeMillis(), kind, event, sample);
        } catch (RuntimeException ignored) { }
    }

    /* One motor's current every CURRENT_READ_S, in turn: intake, agitator, launcher. */
    void readCurrent() {
        double now = runTimer.seconds();
        if (now - currentReadAt < CURRENT_READ_S) return;
        currentReadAt = now;
        int which = currentNext;
        currentNext = (currentNext + 1) % 3;
        DcMotor m = which == 0 ? motors.intake : which == 1 ? motors.agitator : motors.launcher;
        double amps = Double.NaN;
        try { if (m instanceof DcMotorEx) amps = ((DcMotorEx) m).getCurrent(CurrentUnit.AMPS); }
        catch (RuntimeException ignored) { }
        if (which == 0) sample.intakeAmps = amps;
        else if (which == 1) sample.agitatorAmps = amps;
        else sample.launcherAmps = amps;
    }

    /* v64: a DRAINER row for every press or move, and one a second later with the servo current. */
    void watchDrainer(double position, String drainerButton) {
        double now = runTimer.seconds();
        boolean moved = servoWatch.command(now, position);
        if (moved || !drainerButton.isEmpty())
            event("DRAINER", String.format("button=%s command=%.3f moved_command=%s", drainerButton.isEmpty() ? "none(launcher)" : drainerButton, position, moved));
        if (servoWatch.wantsReading(now)) servoWatch.reading(now, servoCurrent.milliamps());
        String result = servoWatch.result(now);
        if (result != null) event("DRAINER", "servo current " + result);
    }

}
