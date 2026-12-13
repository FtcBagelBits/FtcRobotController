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

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.*;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pollen.*;

/** Circle and Calibration Hive Aim share the same view, pose and chassis turn. */
final class PollenDriverAim {
    private final boolean calibration;
    private final ElapsedTime runTimer;
    private final PollenTeleOpTuning tuning;
    private final PollenDriverLog log;
    private final PollenShotLight light = new PollenShotLight();
    PollenHiveCamera camera;             // stays null without a working Limelight
    private String cameraProblem = "";
    IsHiveReadyForShot.Mount mount;
    private final PollenHiveAim aim = new PollenHiveAim();
    PollenAlliance.Saved alliance;
    private PollenHiveAim.Source aimSource = PollenHiveAim.Source.CAMERA;
    private IsHiveReadyForShot.Frame lastFrame;
    private double lastFrameStamp = Double.NaN, lastFrameAt = Double.NEGATIVE_INFINITY;
    final PollenDriverPose pose = new PollenDriverPose();
    private boolean circleWasPressed, aimLeftWas, aimRightWas;
    private double aimTurn;
    // Circle turns the chassis. A fresh camera distance wins over a remembered cell.
    PollenCircleShot circleShot;         // built at START from the INIT rows
    private double anchorFrameStamp = Double.NaN;
    PinpointLocalizer odometry;          // stays null if there is no Pinpoint
    private GoBildaPinpointDriver pinpoint;
    private String odometryProblem = "";

    PollenDriverAim(HardwareMap hardwareMap, ElapsedTime clock, PollenTeleOpTuning tuning,
            PollenDriverLog log, boolean calibration) {
        this.runTimer = clock;
        this.tuning = tuning;
        this.log = log;
        this.calibration = calibration;
        // Circle uses the Pinpoint for heading. Stick driving works without it.
        try {
            if (calibration) {
                // The calibration mode starts at the primary shooter start: zero the Pinpoint there.
                pinpoint = PollenOdometryHardware.device(hardwareMap);
                odometry = PollenOdometryHardware.openZeroed(hardwareMap, pinpoint);
            } else {
                odometry = PollenOdometryHardware.open(hardwareMap);
                pinpoint = PollenOdometryHardware.device(hardwareMap);
            }
        } catch (Exception ex) {
            odometry = null;
            pinpoint = null;
            odometryProblem = "no working Pinpoint";
            log.sample.odometry = "NO PINPOINT: " + odometryProblem;
            RobotLog.ii("PollenTeleOp", "No odometry in this run: %s", ex.toString());
        }
        // Circle aims with the Limelight, using the same camera calibration as the hive autos.
        try {
            PollenHiveSettings.Values cameraSettings = new PollenHiveSettings.Values(PollenHiveSettings.CAMERA, false);
            PollenHiveStore.load(PollenHiveStore.CAMERA, cameraSettings);
            mount = IsHiveReadyForShot.Mount.from(cameraSettings);
            camera = new PollenHiveCamera(hardwareMap, (int) cameraSettings.get("pipeline"));
        } catch (Exception ex) {
            camera = null;
            cameraProblem = ex.toString();
        }
        // Circle aims only at the alliance the last autonomous chose (alliance.properties, newest
        // write wins). No saved choice, or the aim calibration: any hive cell, as before v52.
        alliance = calibration ? null : PollenHiveStore.loadAlliance();
        aim.setCells(PollenAlliance.cells(alliance == null ? 0 : alliance.side));
    }

    void showInit(Telemetry telemetry) {
        telemetry.addData("Circle shot speeds", "40 in %.0f, 50 in %.0f, 60 in %.0f, 70 in %.0f ticks/s",
                circleSpeedAt(40), circleSpeedAt(50), circleSpeedAt(60), circleSpeedAt(70));
        telemetry.addData("Circle aims at", alliance == null ? "ANY hive cell (no alliance saved by an auto)"
                : alliance.describe(System.currentTimeMillis()) + " cells");
        telemetry.addData(tuning.circleFeedSeconds() > 0 ? "Circle = aim + shoot" : "Circle = aim only", camera == null ? "NO CAMERA (" + cameraProblem + ")" : "Limelight " + camera.status
                + (calibration ? ". CALIBRATION: start at the PRIMARY shooter start; D-pad LEFT camera / RIGHT odometry" : ""));
        if (odometry != null) telemetry.addData("Pod offsets", PollenOdometryHardware.appliedOffsets());
        telemetry.addData("Recorded position", odometry == null ? "none (" + odometryProblem + "); the run is still recorded"
                : "Pinpoint " + PollenOdometryHardware.status(pinpoint) + " - keep the robot still during INIT");
    }

    private double circleSpeedAt(double inches) {
        return PollenCircleShot.speedFor(inches, tuning.circleBaseVelocity(), tuning.circleBaseDistanceIn(), tuning.circleTicksPerInch());
    }

    void start(Gamepad gamepad1) {
        circleShot = tuning.circleShot();
        circleWasPressed = gamepad1.circle;
        aim.setTargetLeftIn(tuning.aimTargetLeftIn());
        aimLeftWas = gamepad1.dpad_left;
        aimRightWas = gamepad1.dpad_right;
    }

    void readSensors() {
        updatePose();
        readCamera();
        updateAnchor();
    }

    void stop() {
        logAim(aim.cancel(runTimer.seconds(), pose.heading, "stop"));
        if (circleShot != null) logAim(circleShot.cancel(runTimer.seconds(), "stop"));
        try { if (camera != null) camera.stop(); } catch (RuntimeException ignored) { }
    }

    /** Read once for aiming and recording. Retry without resetting the device or stopping the driver. */
    void updatePose() {
        double now = runTimer.seconds();
        if (odometry == null || !pose.shouldRead(now)) return;
        String event;
        try {
            odometry.update();
            Pose raw = odometry.pose();
            event = pose.update(now, PollenOdometryHardware.status(pinpoint), raw.x(), raw.y(), raw.heading());
            log.sample.position(pose, raw.x(), raw.y(), raw.heading());
        } catch (RuntimeException ex) {
            event = pose.unavailable(now, "READ ERROR " + ex);
            log.sample.position(pose, Double.NaN, Double.NaN, Double.NaN);
        }
        if (log.started()) log.event("ODOMETRY", event);
    }

    /* Keep the newest camera frame and when it arrived (a frame is new when its stamp changes). */
    private void readCamera() {
        if (camera == null) return;
        try {
            IsHiveReadyForShot.Frame f = camera.read();
            if (f != null && (lastFrame == null || f.stamp != lastFrameStamp)) {
                lastFrame = f; lastFrameStamp = f.stamp; lastFrameAt = runTimer.seconds();
            }
        } catch (RuntimeException ex) { cameraProblem = ex.toString(); }
    }

    private IsHiveReadyForShot.Frame freshFrame() {
        return runTimer.seconds() - lastFrameAt <= PollenHiveAim.MAX_FRAME_AGE_S ? lastFrame : null;
    }

    private String aimScreen = "";

    /* Every NEW camera frame that shows one of our cells teaches the odometry where that cell is. */
    private void updateAnchor() {
        if (lastFrame == null || lastFrameStamp == anchorFrameStamp) return;
        anchorFrameStamp = lastFrameStamp;
        PollenHiveAim.Bearing b = PollenHiveAim.bearing(freshFrame(), mount, aim.targetLeftIn(), aim.cells());
        pose.hive.see(runTimer.seconds(), pose.x, pose.y, pose.heading, pose.turnRate, b);
    }

    static final class ShotDistance {
        final double inches;
        final String source;
        ShotDistance(double inches, String source) {
            this.inches = inches;
            this.source = source;
        }
    }

    /** Prefer a fresh view of our cell. Use our last known position if the tags disappear. */
    ShotDistance shotDistance(double now) {
        PollenHiveAim.Bearing b = PollenHiveAim.bearing(freshFrame(), mount, aim.targetLeftIn(), aim.cells());
        if (b != null) return new ShotDistance(b.distanceIn, "camera");
        PollenHiveAnchor.Fix fix = pose.hive.fix(now, pose.x, pose.y);
        if (fix != null) return new ShotDistance(fix.distanceIn, "odometry");
        return new ShotDistance(Double.NaN, "none");
    }

    /* Circle: start (or cancel) an aim; while aiming, the turn comes from PollenHiveAim. */
    double turn(Gamepad gamepad1, PollenAgitatorBackOff backOff) {
        double now = runTimer.seconds();
        if (calibration) {
            if (gamepad1.dpad_left && !aimLeftWas) aimSource = PollenHiveAim.Source.CAMERA;
            if (gamepad1.dpad_right && !aimRightWas) aimSource = PollenHiveAim.Source.ODOMETRY;
        }
        aimLeftWas = gamepad1.dpad_left;
        aimRightWas = gamepad1.dpad_right;
        boolean circle = gamepad1.circle;
        if (circle && !circleWasPressed) startCircle(now, gamepad1, backOff);
        circleWasPressed = circle;
        continueAim(now, gamepad1);
        return aim.active() ? aimTurn : gamepad1.right_stick_x;
    }

    private void startCircle(double now, Gamepad gamepad1, PollenAgitatorBackOff backOff) {
        // Press again to aim from here. Use the remembered cell when tags disappear.
        if (aim.active()) logAim(aim.cancel(now, pose.heading, "restarted_by_circle"));
        PollenHiveAim.Bearing seen = PollenHiveAim.bearing(freshFrame(), mount, aim.targetLeftIn(), aim.cells());
        PollenHiveAnchor.Fix fix = pose.hive.fix(now, pose.x, pose.y);
        String event;
        if (aimSource == PollenHiveAim.Source.CAMERA && seen == null && fix != null) {
            event = aim.startAnchor(now, pose.heading, fix.headingRad, String.format(java.util.Locale.US,
                    "camera=none anchor_cell=%d anchor_distance_in=%.2f anchor_sightings=%d anchor_age_s=%.1f x_in=%.2f y_in=%.2f",
                    fix.cell, fix.distanceIn, fix.sightings, fix.ageS, pose.x, pose.y));
        } else {
            event = aim.start(now, aimSource, pose.heading, pose.x, pose.y, calibration,
                    freshFrame(), now - lastFrameAt, mount);
        }
        logAim(event);
        if (aim.active()) {
            gamepad1.rumble(150);
            // The flywheel starts now, toward the base speed or this distance's speed.
            ShotDistance d = shotDistance(now);
            logAim(circleShot.start(now, d.inches, d.source));
            if (circleShot.active()) backOff.start(now);
        } else {
            gamepad1.rumbleBlips(3);
            logAim(circleShot.cancel(now, "aim_refused"));
        }
    }

    private void continueAim(double now, Gamepad gamepad1) {
        aimTurn = 0;
        // The turn stick cancels the shot too, in any phase (also while spinning up or feeding).
        boolean driverTurning = Math.abs(gamepad1.right_stick_x) > 0.25;
        if (circleShot.active() && driverTurning) logAim(circleShot.cancel(now, "driver_turned"));
        if (!aim.active()) return;
        if (driverTurning || !Double.isFinite(pose.heading)) {
            String reason = Double.isFinite(pose.heading) ? "driver_turned" : "no_heading";
            logAim(aim.cancel(now, pose.heading, reason));
            logAim(circleShot.cancel(now, reason));
            return;
        }
        PollenHiveAim.Output o = aim.tick(now, pose.heading, pose.turnRate, freshFrame(), now - lastFrameAt, mount);
        aimTurn = o.turn;
        aimScreen = o.screen;
        logAim(o.event);
        if (!o.active) {
            gamepad1.rumbleBlips(1);
            // Aim finished: measure the distance again, pointing at the cell, and set the final speed.
            boolean onTarget = "done".equals(aim.finishReason())
                    || Math.abs(aim.finishOffDeg()) <= PollenCircleShot.SHOOT_IF_WITHIN_DEG;
            ShotDistance d = shotDistance(now);
            logAim(circleShot.aimDone(now, onTarget, d.inches, d.source));
        }
    }

    private void logAim(String event) {
        log.event("AIM", event);
    }

    /* The controller light: GREEN / YELLOW / RED (pollen/PollenShotLight.java). */
    void updateLight(Gamepad gamepad1) {
        double now = runTimer.seconds();
        IsHiveReadyForShot.Frame frame = freshFrame();
        PollenHiveAim.Bearing b = PollenHiveAim.bearing(frame, mount, aim.targetLeftIn(), aim.cells());
        PollenHiveAnchor.Fix fix = pose.hive.fix(now, pose.x, pose.y);
        PollenShotLight.Reading r = PollenShotLight.decide(b == null ? Double.NaN : b.distanceIn,
                b == null ? IsHiveReadyForShot.State.UNKNOWN : PollenShotLight.cellState(frame, mount, b.cluster),
                fix == null ? Double.NaN : fix.distanceIn, tuning.lightNearIn(), tuning.lightFarIn());
        PollenShotLight.Color was = light.shown();
        PollenShotLight.Color c = light.update(now, r);
        if (c == null) return;
        try { gamepad1.setLedColor(c.r, c.g, c.b, Gamepad.LED_DURATION_CONTINUOUS); } catch (RuntimeException ignored) { }
        if (c != was) log.event("LIGHT", "LIGHT color=" + c + " why=" + r.why.replace(' ', '_'));
    }

    void show(Telemetry telemetry) {
        telemetry.addData("Aim (Circle)", aim.active() ? aimScreen : aim.lastResult());
        telemetry.addData("Circle shot", circleShot.enabled() ? circleShot.screen() : "off (Circle feed s = 0)");
        PollenHiveAnchor.Fix fix = pose.hive.fix(runTimer.seconds(), pose.x, pose.y);
        telemetry.addData("Light", light.screen());
        telemetry.addData("Pinpoint", pose.status);
        telemetry.addData("Hive by odometry", fix == null ? "not yet (the camera has not seen our cell this run)" : fix.describe());
        if (calibration) {
            PollenHiveAim.Bearing b = PollenHiveAim.bearing(freshFrame(), mount, aim.targetLeftIn());
            telemetry.addData("CALIBRATION source", aimSource + " (D-pad LEFT camera / RIGHT odometry)");
            telemetry.addData("Camera sees", b == null ? "no hive tags" : String.format("cell %d (%d tags): %.1f deg %s, %.0f in",
                    b.cluster, b.tags, Math.abs(b.degrees), b.degrees >= 0 ? "right" : "left", b.distanceIn));
            double sideways = PollenHiveAim.sidewaysToCenter(freshFrame(), mount, pose.y, pose.heading);
            telemetry.addData("Camera sideways correction", Double.isFinite(sideways) ? String.format(
                    "now %.2f in; to center this cell %.2f in (valid with the robot centered on the cell)",
                    mount.sidewaysCorrectionIn, sideways) : "needs hive tags and the Pinpoint");
            telemetry.addData("Odometry", Double.isFinite(pose.x) ? String.format("%.1f in away, %.1f in left, heading %.1f; aim %.1f deg",
                    pose.x, pose.y, Math.toDegrees(pose.heading), PollenHiveAim.odometryAimDegrees(pose.x, pose.y, aim.targetLeftIn())) : "none");
        }

    }

}
