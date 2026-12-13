package org.firstinspires.ftc.teamcode.pollen;

import java.io.File;
import java.util.Locale;

/**
 * Records what the driver and the robot did in PollenBot TeleOp, so a practice run can be studied
 * afterward and a rehearsed move can be turned into part of an autonomous route.
 *
 * One CSV file per TeleOp run, in FIRST/pollen-hive/teleop on the Control Hub. A row is written
 * 20 times a second while anything is happening and once a second while the robot sits idle.
 * Each row has the sticks and buttons, the power sent to every motor, the launcher's measured
 * speed, the battery, and (if the robot has its Pinpoint odometry) where the robot is.
 *
 * PollenBot passes false for both rehearsal marks. L1 clears jams there. Older recordings
 * and practice callers can still use the optional start/end markers.
 *
 * Pure Java (no SDK), so it is tested on a computer. Recording must never stop the robot: every
 * method catches its own errors and simply stops recording.
 */
public final class PollenTeleOpRecorder {
    /** While the robot is doing something: one row this often (20 a second). */
    public static final double ACTIVE_SECONDS = 0.05;
    /** While nothing is commanded and no rehearsal is marked: one row this often. */
    public static final double IDLE_SECONDS = 1.0;

    /** What happened in one loop. The OpMode fills this in; nothing here touches hardware. */
    public static final class Sample {
        /** Driver inputs: sticks -1..1 (forward, right, clockwise are positive), triggers 0..1. */
        public double stickForward, stickStrafe, stickTurn, triggerIn, triggerOut;
        public boolean r1, l1;
        /** Power sent to frontLeft, frontRight, backLeft, backRight. */
        public final double[] wheels = new double[4];
        public double intake, agitator;
        /** Launcher speed asked for and measured, in encoder ticks per second. */
        public double launcherTarget, launcherMeasured = Double.NaN;
        public boolean launching, feeding, reversing;
        /** Pinpoint status text, or why there is no position. */
        public String odometry = "NO PINPOINT";
        /** Position since INIT in route directions (PollenFacing): inches toward the hive, inches
         * left, degrees counterclockwise. NaN without odometry. */
        public double x = Double.NaN, y = Double.NaN, headingDegrees = Double.NaN;
        /** The same position exactly as the Pinpoint reports it (robot's own directions, radians). */
        public double rawX = Double.NaN, rawY = Double.NaN, rawHeading = Double.NaN;
        public double batteryVolts = Double.NaN;
        /** Motor currents in amps (NaN = not read). Read a few times a second, for jam detection
         * (intake, agitator) and launcher tuning: the TeleOp says how often. */
        public double intakeAmps = Double.NaN, agitatorAmps = Double.NaN, launcherAmps = Double.NaN;
        /** v64: position sent to the drainer servo, and the Control Hub's total servo current. */
        public double drainerCommand = Double.NaN, servoMilliamps = Double.NaN;

        /** Both coordinate systems come from the same read. A failed read clears both. */
        public void position(PollenDriverPose pose, double rawX, double rawY, double rawHeading) {
            odometry = pose.status;
            x = pose.x;
            y = pose.y;
            headingDegrees = Math.toDegrees(pose.heading);
            boolean ready = Double.isFinite(pose.heading);
            this.rawX = ready ? rawX : Double.NaN;
            this.rawY = ready ? rawY : Double.NaN;
            this.rawHeading = ready ? rawHeading : Double.NaN;
        }

        public void drainer(PollenServoWatch watch) {
            drainerCommand = watch.command();
            servoMilliamps = watch.milliamps();
        }
    }

    /** What a button press just did, so the OpMode can buzz the gamepad. */
    public enum Mark { NONE, STARTED, ENDED }

    private final PollenHiveTrace file;
    private String problem = "";
    private double lastRowAt = Double.NEGATIVE_INFINITY, lastLoopAt = Double.NaN, slowestLoop;
    private double rehearsalStartedAt;
    private int rehearsal, rehearsals;
    private boolean startWasDown, endWasDown, stopped;

    /** @param file where rows go, or null when recording could not start (TeleOp still runs). */
    public PollenTeleOpRecorder(PollenHiveTrace file) { this.file = file; }

    /** A full Hub still gets the usual controls, feedback and RobotLog events. */
    public static PollenTeleOpRecorder open(File folder, long wallMillis) {
        try {
            return new PollenTeleOpRecorder(PollenRunLog.open(folder, PollenRunLog.Kind.TELEOP, wallMillis));
        } catch (Exception ex) {
            PollenTeleOpRecorder off = new PollenTeleOpRecorder(null);
            off.problem = String.valueOf(ex.getMessage());
            return off;
        }
    }

    public String destination() {
        return file == null ? "OFF: " + problem : file.fileName;
    }

    /** Use the locked INIT values in both the CSV and the Robot Controller log.
     * A null pod description means the Pinpoint never opened. */
    public static String settings(PollenTeleOpTuning tuning, Sample sample, String installed,
            boolean calibration, String pods, String storageLine, boolean cameraOpen,
            PollenAlliance.Saved alliance, IsHiveReadyForShot.Mount mount) {
        return "build=" + PollenConfig.BUILD + " installed=" + installed
                + " opmode=" + (calibration ? "PollenAimCalibration" : "PollenBot") + " launcher=" + tuning.launcherVelocity()
                + " spinup=" + tuning.spinupSeconds() + " agitator=" + tuning.agitatorPower() + " intake_agitator=" + tuning.intakeAgitatorPower()
                + " drain_agitator=" + tuning.drainAgitator() + " drain_reverse=" + tuning.drainReverse()
                + " drive=" + tuning.driveScale() + " settings=" + (tuning.isDefault() ? "DEFAULTS" : "CHANGED")
                + " reverse=" + PollenConfig.LAUNCHER_REVERSE_VELOCITY + " feedBoost=" + PollenConfig.INTAKE_FEED_BOOST
                + " arm=[" + tuning.arm() + "]"
                + " pods=[" + (pods == null ? "none" : pods) + "]"
                + " facing=" + PollenFacing.logName() + " pinpoint=" + (pods == null ? "none" : sample.odometry.replace(' ', '_'))
                + " battery=" + sample.batteryVolts + " storage=[" + storageLine + "]"
                + " camera=" + (cameraOpen ? "open" : "none") + " aim_tolerance_deg=" + PollenHiveAim.TOLERANCE_DEG
                + " aim_target_left_in=" + tuning.aimTargetLeftIn()
                + " circle_feed_s=" + tuning.circleFeedSeconds() + " circle_base_tps=" + tuning.circleBaseVelocity()
                + " circle_ticks_per_in=" + tuning.circleTicksPerInch() + " circle_base_distance_in=" + tuning.circleBaseDistanceIn()
                + " launcher_forward_of_center_in=" + PollenConfig.LAUNCHER_FORWARD_OF_CENTER_IN
                + " light_green_in=" + tuning.lightNearIn() + "-" + tuning.lightFarIn()
                + " backoff_s=" + tuning.backOffSeconds() + " " + tuning.launcherPidf().describe()
                + " aim_alliance=" + (alliance == null ? "ANY" : PollenAlliance.name(alliance.side) + "@" + alliance.wallMs + "_from_" + alliance.source)
                + " lensHeight=" + (mount == null ? "NaN" : mount.lensHeightIn) + " tilt=" + (mount == null ? "NaN" : mount.tiltUpDeg)
                + " sideways=" + (mount == null ? "NaN" : mount.sidewaysCorrectionIn);
    }

    /** START pressed: the column names, then one row with every setting for this run. */
    public void start(long wallMillis, String settings, Sample s) {
        if (file == null) return;
        try {
            file.row(0, false, "t_s", "wall_ms", "kind", "rehearsal", "note",
                    "stick_forward", "stick_strafe", "stick_turn", "trigger_in", "trigger_out", "r1", "l1",
                    "wheel_fl", "wheel_fr", "wheel_bl", "wheel_br", "intake_cmd", "agitator_cmd",
                    "launcher_target_tps", "launcher_measured_tps", "launching", "feeding", "reversing",
                    "odom_status", "x_in", "y_in", "heading_deg", "raw_x_in", "raw_y_in", "raw_heading_rad",
                    "battery_v", "slowest_loop_ms", "intake_amps", "agitator_amps", "launcher_amps", "drainer_cmd", "servo_ma");
            row(0, wallMillis, "START", settings, s, true);
        } catch (RuntimeException ignored) { }
    }

    /**
     * Every loop after START.
     * @param markStart optional practice start button
     * @param markEnd optional practice end button
     * @return what the buttons just did (only on the loop where the button goes down).
     */
    public Mark loop(double now, long wallMillis, boolean markStart, boolean markEnd, Sample s) {
        Mark mark = Mark.NONE;
        try {
            if (!Double.isNaN(lastLoopAt)) slowestLoop = Math.max(slowestLoop, now - lastLoopAt);
            lastLoopAt = now;
            // Buttons act once, when they go down. L1 while already rehearsing ends that
            // rehearsal and starts the next one at the same spot.
            if (markStart && !startWasDown) {
                if (rehearsal != 0) row(now, wallMillis, "MARK_END", "ended by the next L1", s, true);
                rehearsal = ++rehearsals;
                rehearsalStartedAt = now;
                row(now, wallMillis, "MARK_START", "", s, true);
                mark = Mark.STARTED;
            } else if (markEnd && !endWasDown && rehearsal != 0) {
                row(now, wallMillis, "MARK_END", "", s, true);
                rehearsal = 0;
                mark = Mark.ENDED;
            }
            startWasDown = markStart;
            endWasDown = markEnd;
            double every = rehearsal != 0 || active(s) ? ACTIVE_SECONDS : IDLE_SECONDS;
            // The tiny allowance keeps 0.05 s from being missed by a rounding error in the clock.
            if (mark == Mark.NONE && now - lastRowAt >= every - 1e-6) row(now, wallMillis, "SAMPLE", "", s, false);
        } catch (RuntimeException ignored) { }
        return mark;
    }

    /** The OpMode ended (STOP pressed, or the match timer). A rehearsal still open ends here. */
    public void stop(double now, long wallMillis, Sample s) {
        if (stopped) return;
        stopped = true;
        try {
            if (rehearsal != 0) row(now, wallMillis, "MARK_END", "ended by STOP", s, true);
            rehearsal = 0;
            row(now, wallMillis, "STOP", "", s, true);
        } catch (RuntimeException ignored) { }
        finally { close(); }
    }

    /** Also used when collecting START settings fails after opening the file. */
    public void close() {
        try { if (file != null) file.close(); } catch (RuntimeException ignored) { }
    }

    /** "recording (12 kB)", "NOT RECORDING" or "STOPPED: why": the file only, no rehearsal hint. */
    public String recordingStatus() {
        if (file == null) return problem.isEmpty() ? "NOT RECORDING" : "NOT RECORDING (" + problem + ")";
        return "open".equals(file.status)
                ? String.format(Locale.US, "recording (%d kB)", file.bytes() / 1024) : "STOPPED: " + file.status;
    }

    /** One line for the Driver Hub screen, for a mode that uses the rehearsal marks. */
    public String screen(double now) {
        String recording = recordingStatus();
        if (rehearsal != 0) return String.format(Locale.US, "REHEARSAL %d: %.1f s (Triangle = end) | %s",
                rehearsal, now - rehearsalStartedAt, recording);
        return recording + " | L1 = start a rehearsal" + (rehearsals == 0 ? "" : " (" + rehearsals + " so far)");
    }

    /** One event row (kind AIM, note = what happened) written right away, e.g. a Circle aim turn. */
    public void event(double now, long wallMillis, String note, Sample s) {
        event(now, wallMillis, "AIM", note, s);
    }

    /** One event row of any kind, written right away: SHOT (PollenShotLog), LAUNCHER (a volley's
     * spin-up and dips, PollenLauncherWatch), AIM. */
    public void event(double now, long wallMillis, String kind, String note, Sample s) {
        try { if (!stopped) row(now, wallMillis, kind, note, s, true); } catch (RuntimeException ignored) { }
    }

    /** The rehearsal being recorded right now (1, 2, 3...), or 0. */
    public int rehearsal() { return rehearsal; }
    /** How many rehearsals have been started in this run. */
    public int rehearsals() { return rehearsals; }

    /** Is the driver asking for anything, or is anything still spinning? */
    private static boolean active(Sample s) {
        boolean active = s.r1 || s.l1 || s.launching || s.feeding || s.reversing
                || s.intake != 0 || s.agitator != 0 || s.launcherTarget != 0
                || Math.abs(s.launcherMeasured) > 50; // still coasting down after a shot
        for (double w : s.wheels) active |= w != 0;
        return active;
    }

    private void row(double now, long wallMillis, String kind, String note, Sample s, boolean flush) {
        if (file == null) return;
        lastRowAt = now;
        file.row(now, flush, now, wallMillis, kind, rehearsal, note,
                s.stickForward, s.stickStrafe, s.stickTurn, s.triggerIn, s.triggerOut, s.r1, s.l1,
                s.wheels[0], s.wheels[1], s.wheels[2], s.wheels[3], s.intake, s.agitator,
                s.launcherTarget, s.launcherMeasured, s.launching, s.feeding, s.reversing,
                s.odometry, s.x, s.y, s.headingDegrees, s.rawX, s.rawY, s.rawHeading,
                s.batteryVolts, slowestLoop * 1000, s.intakeAmps, s.agitatorAmps, s.launcherAmps, s.drainerCommand, s.servoMilliamps);
        slowestLoop = 0;
    }
}
