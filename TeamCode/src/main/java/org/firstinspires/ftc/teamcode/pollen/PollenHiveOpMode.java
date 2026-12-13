package org.firstinspires.ftc.teamcode.pollen;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.*;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import java.io.File;
import java.util.Locale;

/**
 * Hardware adapter for the two match plans and stationary calibration. Normal use: place the robot,
 * pick the auto, INIT, START. Every number is in the INIT menu with its default
 * (PollenHiveSettings); anything that differs from the default is marked CHANGED. D-pad up/down =
 * row, LB/RB = jump 5 rows, left/right = change, Triangle = this row to default, Circle = route
 * rows to default, preserving alliance and camera, Square = save the changes on the Hub.
 */
public abstract class PollenHiveOpMode extends OpMode {
    protected abstract PollenHiveRoute.Plan plan();

    private boolean secondary() {
        return plan() == PollenHiveRoute.Plan.SECONDARY;
    }

    protected PollenHiveAuto.Run run() {
        return PollenHiveAuto.Run.MATCH;
    }

    private File reportFile;
    private String reportError = "";
    private PollenHiveTrace trace;
    private double traceAt = -1, appliedLauncher, appliedIntake, appliedAgitator, decisionVelocity;
    private double[] appliedWheels = new double[4], lastPose = {0, 0, 0}, rawPose = {0, 0, 0};
    private IsHiveReadyForShot.Frame recentFrame;
    private static final String[] MOTOR_NAMES = {
        "frontLeft", "frontRight", "backLeft", "backRight", "pollenLauncher", "intake", "agitator"
    };

    private DcMotor[] motors() {
        return new DcMotor[] {drive[0], drive[1], drive[2], drive[3], launcher, intake, agitator};
    }

    private IsHiveReadyForShot initHive;
    private String initProfile = "";
    private final ElapsedTime clock = new ElapsedTime();
    private final DcMotor[] drive = new DcMotor[4];
    private DcMotorEx launcher;
    private DcMotor intake, agitator;
    private Servo drainer;
    private PollenDrainer arm;
    private PinpointLocalizer localizer;
    private GoBildaPinpointDriver pinpoint;
    private PollenHiveRoute settings;
    private PollenHiveSettings.Values cameraSettings;
    private PollenHiveCamera camera;
    private String cameraProblem = "",
            loadMessage = "",
            message = "",
            storageLine = "",
            storageWarning = "";
    private IsHiveReadyForShot hive;
    private PollenHiveAuto auto;
    private PollenHiveAuto.Output last;
    private String fault, logged = "";
    // v62 match autos: keep going through a moved robot, a sensor gap or a hardware error.
    private final PollenPoseGuard poseGuard = new PollenPoseGuard();
    private final PollenGyroDrift gyroDrift = new PollenGyroDrift();
    private final PollenFlywheelBrake flywheelBrake = new PollenFlywheelBrake(); // v69
    private final PollenJamClear jamClear = new PollenJamClear();
    private boolean autoStarted, wasReady = true;
    private int errorsInRow, reanchors;
    private String lastError = "", zeroLine = "";
    private double[] initMark = {0, 0, 0};
    private double initMarkAt;
    private int row;
    private boolean up, down, left, right, lb, rb, square, triangle, circle;

    /** Alliance last written to alliance.properties by this OpMode (0 = not yet). */
    private int savedAlliance;

    private double displayAt = -1, hiveLogAt = -1, hiveLogStamp = Double.NaN;

    private String fileName() {
        if (matchSetup()) return plan().profile;
        return secondary() ? PollenHiveStore.SECONDARY : PollenHiveStore.PRIMARY;
    }

    /**
     * Screen order of the route rows (PollenHiveRoute.menuOrder): checks first, Execution hidden in
     * matches.
     */
    private int[] order;

    private int routeRows() {
        return order.length;
    }

    private int rows() {
        return routeRows() + cameraSettings.v.length;
    }

    private PollenHiveSettings.Values table(int r) {
        return r < routeRows() ? settings.values : cameraSettings;
    }

    private boolean matchSetup() {
        return run() == PollenHiveAuto.Run.MATCH;
    }

    private int index(int r) {
        return r >= routeRows() ? r - routeRows() : order[r];
    }

    /** Screen row of the first collection tuning row (marked [flower]), or -1. */
    private int firstCollectionRow() {
        for (int r = 0; r < routeRows(); r++)
            if (settings.values.rows[order[r]].key.startsWith("collection.")) return r;
        return -1;
    }

    private String allianceLine() {
        return settings.needsMatchAlliance()
                ? "Choose alliance: LEFT = RED, RIGHT = BLUE"
                : IsHiveReadyForShot.clusterName(
                        IsHiveReadyForShot.allowedCells(secondary(), settings.side())[0]);
    }

    @Override
    public final void init() {
        arm = PollenDrainerHold.load();
        PollenDrainerHold.holdUp(hardwareMap, arm.up());
        settings = new PollenHiveRoute(plan());
        cameraSettings = new PollenHiveSettings.Values(PollenHiveSettings.CAMERA, false);
        // Preserve the v84 first-run inheritance for robots without a side-flower file.
        String routeStatus =
                matchSetup() && !secondary()
                        ? PollenHiveStore.load(fileName(), "primary-angled", settings.values)
                        : PollenHiveStore.load(fileName(), settings.values);
        loadMessage =
                "Auto: "
                        + routeStatus
                        + ". Camera: "
                        + PollenHiveStore.load(PollenHiveStore.CAMERA, cameraSettings)
                        + ".";
        order = settings.menuOrder(run());
        row = 0;
        if (matchSetup()) {
            settings.beginMatchSetup();
            left = gamepad1.dpad_left;
            right = gamepad1.dpad_right;
        }
        // Room left for reports and traces, read once. A full trace budget is shown before START.
        try {
            PollenRunLog.Storage storage = PollenHiveStore.storage();
            storageLine = storage.line();
            storageWarning = storage.warning();
        } catch (Exception ex) {
            storageLine = "unknown (" + ex + ")";
        }
        try {
            drainer = hardwareMap.tryGet(Servo.class, PollenDrainerHold.SERVO_NAME);
            for (int i = 0; i < 4; i++) {
                drive[i] = hardwareMap.get(DcMotor.class, PollenConfig.DRIVE_NAMES[i]);
                drive[i].setPower(0);
                drive[i].setDirection(
                        PollenConfig.DRIVE_REVERSED[i]
                                ? DcMotorSimple.Direction.REVERSE
                                : DcMotorSimple.Direction.FORWARD);
                drive[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                drive[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }
            launcher = hardwareMap.get(DcMotorEx.class, "pollenLauncher");
            launcher.setPower(0);
            launcher.setDirection(DcMotorSimple.Direction.REVERSE);
            launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            // A controller may refuse optional tuning. Keep its existing gains and log the failure.
            try {
                launcher.setPIDFCoefficients(
                        DcMotor.RunMode.RUN_USING_ENCODER,
                        new PIDFCoefficients(
                                PollenLauncherPidf.P,
                                PollenLauncherPidf.I,
                                PollenLauncherPidf.D,
                                PollenLauncherPidf.F));
            } catch (RuntimeException ex) {
                RobotLog.ee("PollenHive", "Keeping controller gains: " + ex);
            }
            intake = hardwareMap.get(DcMotor.class, "intake");
            intake.setPower(0);
            intake.setDirection(DcMotorSimple.Direction.FORWARD);
            agitator = hardwareMap.get(DcMotor.class, "agitator");
            agitator.setPower(0);
            agitator.setDirection(DcMotorSimple.Direction.REVERSE);
            for (DcMotor m : new DcMotor[] {intake, agitator}) {
                m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            }
            PollenHiveHardware.requireDistinct(MOTOR_NAMES, motors());
            pinpoint = PollenOdometryHardware.device(hardwareMap);
            localizer = PollenOdometryHardware.openZeroed(hardwareMap, pinpoint);
        } catch (Exception ex) {
            fault = ex.toString();
            zero();
        }
        // A missing camera disables hive-gated volleys. The primary preload can still fire.
        try {
            camera = new PollenHiveCamera(hardwareMap, (int) cameraSettings.get("pipeline"));
        } catch (Exception ex) {
            camera = null;
            cameraProblem = ex.toString();
        }
        init_loop();
    }

    @Override
    public final void init_loop() {
        menu();
        try {
            if (localizer != null) {
                localizer.update();
                zeroAgainIfMoved();
            }
        } catch (Exception ex) {
            if (matchSetup()) zeroLine = "Pinpoint read failed: " + ex;
            else fault = ex.toString();
        }
        try {
            if (camera != null && camera.pipeline() != (int) cameraSettings.get("pipeline"))
                camera.setPipeline((int) cameraSettings.get("pipeline"));
        } catch (Exception ex) {
            cameraProblem = ex.toString();
        }
        String validation = "READY";
        try {
            validateForStart();
        } catch (Exception ex) {
            validation =
                    !matchSetup()
                            ? "BLOCKED: " + ex.getMessage()
                            : settings.needsMatchAlliance()
                                    ? "CHOOSE ALLIANCE: LEFT = RED, RIGHT = BLUE (without it START"
                                          + " lets the camera pick our cell)"
                                    : "FIX THIS: "
                                            + ex.getMessage()
                                            + " (START would use the default settings)";
        }
        IsHiveReadyForShot.Mount mount = IsHiveReadyForShot.Mount.from(cameraSettings);
        int changed = settings.values.changedCount() + cameraSettings.changedCount();
        int unsaved = settings.values.unsavedCount() + cameraSettings.unsavedCount();
        if (matchSetup() && row > 3) telemetry.addData("Alliance", allianceLine());
        telemetry.addData("Status", fault == null ? validation : fault);
        for (int r = Math.max(0, Math.min(row - 3, rows() - 7));
                r <= Math.min(rows() - 1, Math.max(row + 3, 6));
                r++)
            telemetry.addLine(
                    (r == row ? "> " : "   ")
                            + (r + 1)
                            + "/"
                            + rows()
                            + "  "
                            + (r == routeRows()
                                    ? "[camera] "
                                    : matchSetup() && r == firstCollectionRow() ? "[flower] " : "")
                            + (matchSetup() && r == 0
                                    ? "Alliance: " + allianceLine()
                                    : table(r).line(index(r))));
        telemetry.addLine(
                "D-pad row/value, LB/RB jump 5. Triangle: row to default. Circle: ROUTE defaults"
                    + " (keeps alliance/camera). Square: save.");
        telemetry.addLine(message.isEmpty() ? loadMessage : message);
        telemetry.addData("BUILD", PollenConfig.BUILD);
        telemetry.addData("RUN", run() + " / LIVE");
        if (matchSetup()) {
            telemetry.addData(
                    "Plan",
                    secondary()
                            ? "Wait for UP, shoot, end flower, return, shoot, outer park"
                            : "Shoot, side flower, return, wait for UP, shoot, inner park");
            telemetry.addData(
                    "Shot spot",
                    "%.1f in forward, %.1f in left, aim %.1f deg",
                    settings.shotX(),
                    settings.shotY(),
                    Math.toDegrees(settings.shotHeading()));
            if (settings.flowerDrainOff()) telemetry.addLine("Flower pickup OFF");
        } else {
            telemetry.addLine("One stationary volley. NO DRIVE.");
        }
        telemetry.addData(
                "SETTINGS",
                changed == 0
                        ? "all defaults"
                        : "*** "
                                + changed
                                + " CHANGED FROM DEFAULT: "
                                + join(
                                        settings.values.changedSummary(),
                                        cameraSettings.changedSummary())
                                + " ***");
        if (unsaved > 0)
            telemetry.addData(
                    "UNSAVED", unsaved + " edit(s): Square saves, Circle = route defaults");
        telemetry.addData("Hive cell camera sees", hiveView(mount));
        telemetry.addData(
                "Camera calibration",
                mount.problem().isEmpty()
                        ? String.format(
                                Locale.US,
                                "tilt %.1f deg, lens %.2f in",
                                mount.tiltUpDeg,
                                mount.lensHeightIn)
                        : "NOT CALIBRATED - hive-gated feed disabled");
        if (matchSetup()) {
            telemetry.addData(
                    "Park by working / idle (s from START)",
                    settings.parkEnabled()
                            ? String.format(
                                    Locale.US,
                                    "%.1f / %.1f (drive %.2f s)",
                                    settings.activeParkAt(),
                                    settings.idleParkAt(),
                                    settings.collectionParkSeconds())
                            : "OFF");
            telemetry.addData("Estimated collection trip s", "%.1f", settings.collectionEstimate());
        }
        telemetry.addData("Arm", arm);
        telemetry.addData("Pod offsets", PollenOdometryHardware.appliedOffsets());
        telemetry.addData("Odometry", PollenOdometryHardware.status(pinpoint));
        if (localizer != null) PollenOdometryHardware.showPose(telemetry, localizer.pose());
        if (!zeroLine.isEmpty()) telemetry.addData("Start position", zeroLine);
        telemetry.addData("Hub storage", storageLine);
        if (!storageWarning.isEmpty()) telemetry.addData("STORAGE WARNING", storageWarning);
        telemetry.update();
    }

    /**
     * v62: the robot was moved after INIT (or its gyro drifts because it was moved DURING INIT).
     * Once it has been still for a second, calibrate and zero again.
     */
    private void zeroAgainIfMoved() {
        Pose p = localizer.pose();
        double now = clock.seconds();
        if (gyroDrift.update(now, p.heading())
                && "READY".equals(PollenOdometryHardware.status(pinpoint))) {
            zeroNow("gyro was drifting: calibrated again, keep the robot still");
            return;
        }
        if (Math.hypot(p.x() - initMark[0], p.y() - initMark[1]) > .2
                || Math.abs(PollenOdometryDrive.wrap(p.heading() - initMark[2]))
                        > Math.toRadians(1)) {
            initMark = new double[] {p.x(), p.y(), p.heading()};
            initMarkAt = now;
        }
        boolean away =
                Math.hypot(p.x(), p.y()) > .5
                        || Math.abs(PollenOdometryDrive.wrap(p.heading())) > Math.toRadians(2);
        if (!away) return;
        zeroLine = "MOVED since INIT: hold it still and it zeroes itself";
        if (now - initMarkAt < 1 || !"READY".equals(PollenOdometryHardware.status(pinpoint)))
            return;
        zeroNow("zeroed again after the robot was moved");
    }

    private void zeroNow(String why) {
        localizer = PollenOdometryHardware.openZeroed(hardwareMap, pinpoint);
        initMark = new double[3];
        initMarkAt = clock.seconds();
        gyroDrift.reset();
        zeroLine = why;
    }

    private void validateForStart() {
        settings.validateForStart(matchSetup());
        if (matchSetup() && drainer == null && !settings.flowerDrainOff())
            throw new IllegalStateException(
                    "LIVE flower drain requires servo " + PollenDrainerHold.SERVO_NAME);
    }

    /**
     * RED or BLUE chosen: write it for TeleOp Circle (PollenAlliance). AUTO (detect) writes
     * nothing.
     */
    private void rememberAlliance() {
        int side = settings.side();
        if ((side != PollenAlliance.RED && side != PollenAlliance.BLUE) || side == savedAlliance)
            return;
        try {
            PollenHiveStore.saveAlliance(side, getClass().getSimpleName());
            savedAlliance = side;
            record("ALLIANCE saved for TeleOp Circle: " + PollenAlliance.name(side));
        } catch (Exception ex) {
            message = "Alliance NOT saved for TeleOp: " + ex.getMessage();
        }
    }

    private void menu() {
        int n = rows();
        if (gamepad1.dpad_up && !up) row = (row + n - 1) % n;
        if (gamepad1.dpad_down && !down) row = (row + 1) % n;
        if (gamepad1.left_bumper && !lb) row = Math.max(0, row - 5);
        if (gamepad1.right_bumper && !rb) row = Math.min(n - 1, row + 5);
        int delta = (gamepad1.dpad_right && !right ? 1 : 0) - (gamepad1.dpad_left && !left ? 1 : 0);
        boolean allianceRow = matchSetup() && row == 0;
        if (delta != 0) {
            if (allianceRow) settings.selectMatchAlliance(delta > 0);
            else table(row).edit(index(row), delta);
            rememberAlliance();
        }
        if (gamepad1.triangle && !triangle) {
            if (allianceRow) settings.beginMatchSetup();
            else table(row).reset(index(row));
            message = "Selected row reset";
        }
        if (gamepad1.circle && !circle) {
            double profileSide = settings.values.get("side");
            settings.values.resetAll();
            if (matchSetup()) settings.values.set("side", profileSide);
            message = "Route defaults restored (Square saves)";
        }
        if (gamepad1.square && !square) {
            try {
                settings.validate(matchSetup());
                PollenHiveStore.save(fileName(), settings.values);
                PollenHiveStore.save(PollenHiveStore.CAMERA, cameraSettings);
                message =
                        "SAVED on the Hub: "
                                + nonEmpty(
                                        join(
                                                settings.values.changedSummary(),
                                                cameraSettings.changedSummary()),
                                        "all defaults");
                RobotLog.ii(
                        "PollenHive",
                        "SAVED %s: %s | camera: %s",
                        fileName(),
                        settings.values.overrides(),
                        cameraSettings.overrides());
            } catch (Exception ex) {
                message = "NOT SAVED: " + ex.getMessage();
            }
        }
        up = gamepad1.dpad_up;
        down = gamepad1.dpad_down;
        left = gamepad1.dpad_left;
        right = gamepad1.dpad_right;
        lb = gamepad1.left_bumper;
        rb = gamepad1.right_bumper;
        square = gamepad1.square;
        triangle = gamepad1.triangle;
        circle = gamepad1.circle;
    }

    /** What the camera sees behind the robot right now (INIT only; nothing is locked yet). */
    private String hiveView(IsHiveReadyForShot.Mount mount) {
        if (settings.needsMatchAlliance()) {
            initHive = null;
            return "Choose RED or BLUE to select the target cell";
        }
        int side = settings.side();
        String prefix = side == 0 ? "" : "Side forced " + (side == 1 ? "RED" : "BLUE") + ": ";
        if (!secondary())
            return prefix
                    + "Primary preload skips Hive UP"
                    + (matchSetup() && camera == null ? " | NO CAMERA: return shot disabled" : "");
        if (camera == null)
            return prefix + "NO CAMERA (" + cameraProblem + ") - hive-gated feed disabled";
        int[] allowed = IsHiveReadyForShot.allowedCells(secondary(), side);
        String profile = cameraSettings.overrides().toString() + "/" + side;
        if (initHive == null || !profile.equals(initProfile)) {
            initProfile = profile;
            initHive = new IsHiveReadyForShot(mount, allowed);
        }
        double now = clock.seconds();
        initHive.updateForAutonomous(camera.read(), now);
        return prefix
                + IsHiveReadyForShot.clusterName(initHive.cluster())
                + ": "
                + initHive.state(now)
                + " / "
                + initHive.reason;
    }

    @Override
    public final void start() {
        clock.reset();
        try {
            reportFile = PollenHiveStore.newReport(run().toString().toLowerCase(Locale.US));
            trace =
                    new PollenHiveTrace(
                            new File(PollenHiveStore.folder(), "traces"), reportFile.getName());
            trace.row(
                    0,
                    true,
                    "t_s",
                    "wall_ms",
                    "kind",
                    "phase",
                    "reason",
                    "decision_inputs",
                    "execution",
                    "odom_status",
                    "x_in",
                    "y_in",
                    "heading_deg",
                    "raw_x_in",
                    "raw_y_in",
                    "raw_heading_rad",
                    "decision_launcher_tps",
                    "requested_forward",
                    "requested_strafe",
                    "requested_turn",
                    "applied_wheels_FL_FR_BL_BR",
                    "requested_launcher_tps",
                    "applied_launcher_tps",
                    "measured_launcher_tps",
                    "applied_intake",
                    "applied_agitator",
                    "feed_requested",
                    "hive_state",
                    "cell",
                    "hive_reason",
                    "frame_stamp",
                    "camera_status",
                    "tags_id_xyz_m_height_in",
                    "battery_v",
                    "launcher_current_a",
                    "frontLeft",
                    "frontRight",
                    "backLeft",
                    "backRight",
                    "pollenLauncher",
                    "intake",
                    "agitator",
                    "drainer_down");
        } catch (Exception ex) {
            reportError = ex.toString();
        }
        if (fault == null && matchSetup()) {
            for (String warning : settings.prepareMatch(drainer != null))
                record("WARNING " + warning);
        }
        record(
                "START build="
                        + PollenConfig.BUILD
                        + " opmode="
                        + getClass().getSimpleName()
                        + " wall_ms="
                        + System.currentTimeMillis()
                        + " run="
                        + run()
                        + " secondary="
                        + secondary()
                        + " makeRoom=false settings="
                        + settings
                        + " camera="
                        + cameraSettings.overrides()
                        + " unsaved_route="
                        + settings.values.unsavedCount()
                        + " unsaved_camera="
                        + cameraSettings.unsavedCount());
        // Every camera value in effect (the line above has only the rows that differ from the
        // defaults).
        StringBuilder cameraValues = new StringBuilder();
        for (int i = 0; i < cameraSettings.v.length; i++)
            cameraValues
                    .append(i == 0 ? "" : ", ")
                    .append(cameraSettings.rows[i].key)
                    .append('=')
                    .append(cameraSettings.v[i]);
        record(
                "FACING "
                        + PollenFacing.logName()
                        + " collect_heading_deg="
                        + Math.toDegrees(settings.collectHeading()));
        record(
                "CAMERA_VALUES "
                        + cameraValues
                        + " camera_open="
                        + (camera == null ? "false (" + cameraProblem + ")" : "true"));
        record("ARM " + arm);
        record("PODS " + PollenOdometryHardware.appliedOffsets());
        record(
                "HUB installed="
                        + PollenHiveStore.installed()
                        + " trace="
                        + (trace == null ? "NONE (" + reportError + ")" : trace.fileName)
                        + " storage=["
                        + storageLine
                        + "]");
        DcMotor[] mapped = motors();
        for (int i = 0; i < mapped.length; i++)
            record("MAP " + PollenHiveHardware.identity(MOTOR_NAMES[i], mapped[i]));
        if (fault != null) {
            zero();
            record("FAULT at START " + fault);
            traceSample(0, "FAULT", true);
            return;
        }
        try {
            validateForStart();
            if (matchSetup())
                readPose(); // becomes zero; loop() waits for it if it is not ready yet
            else {
                localizer.update();
                String odometryStatus = PollenOdometryHardware.status(pinpoint);
                if (!"READY".equals(odometryStatus))
                    throw new IllegalStateException("Pinpoint at START: " + odometryStatus);
                Pose p = localizer.pose();
                poseGuard.update(new double[] {p.x(), p.y(), p.heading()}, true);
                if (!Double.isFinite(p.x())
                        || !Double.isFinite(p.y())
                        || !Double.isFinite(p.heading()))
                    throw new IllegalStateException("Pinpoint returned an invalid pose at START");
                if (Math.hypot(p.x(), p.y()) > .5
                        || Math.abs(PollenOdometryDrive.wrap(p.heading())) > Math.toRadians(2))
                    throw new IllegalStateException(
                            "Pinpoint is away from the INIT zero. Stop and INIT with the robot in"
                                + " place.");
                record(
                        String.format(
                                Locale.US,
                                "PINPOINT START raw_in=%.2f,%.2f raw_heading_deg=%.2f",
                                p.x(),
                                p.y(),
                                Math.toDegrees(p.heading())));
            }
            IsHiveReadyForShot.Mount mount = IsHiveReadyForShot.Mount.from(cameraSettings);
            hive =
                    new IsHiveReadyForShot(
                            mount, IsHiveReadyForShot.allowedCells(secondary(), settings.side()));
            auto = new PollenHiveAuto(settings, hive, run());
            savedAlliance = 0;
            rememberAlliance(); // START always refreshes the time, so the newest run wins
            RobotLog.ii(
                    "PollenHive",
                    "START build=%s secondary=%s camera=%s changed=[%s] settings=%s | camera %s",
                    PollenConfig.BUILD,
                    secondary(),
                    camera == null ? cameraProblem : "open",
                    join(settings.values.changedSummary(), cameraSettings.changedSummary()),
                    settings,
                    cameraSettings.overrides());
            if (poseGuard.started()) beginAuto();
        } catch (Exception ex) {
            fault = ex.toString();
            zero();
            record("FAULT at START " + fault);
            traceSample(clock.seconds(), "FAULT", true);
        }
    }

    /** v70: the INIT rows' P and F. If the hub refuses them, its previous gains stay in use. */
    private void sendLauncherGains() {
        try {
            launcher.setPIDFCoefficients(
                    DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(
                            settings.launcherP(),
                            PollenLauncherPidf.I,
                            PollenLauncherPidf.D,
                            settings.launcherF()));
            record(
                    String.format(
                            Locale.US,
                            "LAUNCHER gains p=%.1f f=%.2f",
                            settings.launcherP(),
                            settings.launcherF()));
        } catch (RuntimeException ex) {
            record("WARNING launcher gains not sent, keeping previous gains: " + ex);
        }
    }

    private void beginAuto() {
        sendLauncherGains();
        double now = clock.seconds();
        auto.start(now, matchSetup() ? 0 : now);
        autoStarted = true;
        if (matchSetup())
            record(
                    String.format(
                            Locale.US,
                            "ZERO at START raw_in=%.2f,%.2f raw_heading_deg=%.2f%s",
                            rawPose[0],
                            rawPose[1],
                            Math.toDegrees(rawPose[2]),
                            Math.hypot(rawPose[0], rawPose[1]) > .5
                                            || Math.abs(PollenOdometryDrive.wrap(rawPose[2]))
                                                    > Math.toRadians(2)
                                    ? " WARNING moved since INIT"
                                    : ""));
    }

    /** Reads the Pinpoint. In a match auto a failed read means "no position now", never the end. */
    private double[] readPose() {
        boolean ready = false;
        double[] raw = null;
        try {
            localizer.update();
            Pose p = localizer.pose();
            raw = new double[] {p.x(), p.y(), p.heading()};
            ready = "READY".equals(PollenOdometryHardware.status(pinpoint));
            rawPose = raw;
        } catch (RuntimeException ex) {
            if (!matchSetup()) throw ex;
            note("Pinpoint read failed: " + ex);
        }
        double[] p = poseGuard.update(raw, ready);
        if (poseGuard.ready() != wasReady) {
            wasReady = poseGuard.ready();
            record(
                    wasReady
                            ? "PINPOINT back"
                            : "WARNING PINPOINT not ready: "
                                    + PollenOdometryHardware.status(pinpoint));
        }
        if (poseGuard.reanchors() != reanchors) {
            reanchors = poseGuard.reanchors();
            record(
                    "WARNING Pinpoint restarted: going on from the last position, which may be a"
                        + " few inches off");
        }
        return p;
    }

    /** Log an error once, not every loop. */
    private void note(String text) {
        if (!text.equals(lastError)) {
            lastError = text;
            record("WARNING " + text);
            RobotLog.ee("PollenHive", text);
        }
    }

    @Override
    public final void loop() {
        double now = clock.seconds();
        try {
            if (fault != null || auto == null) {
                zero();
                telemetry.addData("BLOCKED", fault);
                telemetry.update();
                return;
            }
            double[] p = readPose();
            if (!autoStarted) {
                if (!poseGuard.started()) {
                    zero();
                    telemetry.addData(
                            "WAITING", "Pinpoint " + PollenOdometryHardware.status(pinpoint));
                    telemetry.update();
                    return;
                }
                beginAuto();
                now = clock.seconds();
            }
            double[] pose = PollenFacing.routePose(p[0], p[1], p[2]);
            lastPose = pose;
            boolean ready = poseGuard.ready();
            boolean checkingHive = auto.checksHive();
            IsHiveReadyForShot.Frame frame = camera != null && checkingHive ? camera.read() : null;
            recentFrame = frame;
            double velocity =
                    matchSetup() ? PollenHiveHardware.velocity(launcher) : launcher.getVelocity();
            decisionVelocity = velocity;
            last = auto.tick(now, frame, pose[0], pose[1], pose[2], velocity, ready);
            applyCommands(now, velocity);
            String event = last.phase + " / " + hive.state(now) + " / feed=" + last.feed;
            boolean transition = !event.equals(logged);
            if (transition) {
                RobotLog.ii(
                        "PollenHive",
                        "t=%.3f %s reason=%s pose=%.2f,%.2f,%.2f",
                        now,
                        event,
                        last.reason,
                        pose[0],
                        pose[1],
                        pose[2]);
                record(
                        String.format(
                                Locale.US,
                                "%s reason=%s poseIn=%.2f,%.2f headingDeg=%.2f",
                                event,
                                last.reason,
                                pose[0],
                                pose[1],
                                Math.toDegrees(pose[2])));
                record("DECISION " + last.decision);
                logged = event;
            }
            traceSample(now, transition ? "TRANSITION" : "SAMPLE", transition);
            // While shooting or waiting to shoot, log what the camera saw on every new camera
            // frame, with
            // feed and launcher speed, so misses caused by our own balls or vibration show up in
            // the log.
            double stamp = frame == null ? Double.NaN : frame.stamp;
            if (checkingHive && (frame == null ? now - hiveLogAt >= .2 : stamp != hiveLogStamp)) {
                hiveLogAt = now;
                hiveLogStamp = stamp;
                RobotLog.ii(
                        "PollenHive",
                        "t=%.3f HIVE stamp=%.1f cell=%d tags=%d height=%.1fin sideways=%.1fin"
                            + " state=%s feed=%s launcher=%.0f reason=%s pose=%.2f,%.2f,%.1fdeg",
                        now,
                        stamp,
                        hive.cluster(),
                        hive.lastTagCount,
                        hive.lastHeightIn,
                        hive.lastSidewaysIn,
                        hive.state(now),
                        last.feed,
                        velocity,
                        hive.reason,
                        pose[0],
                        pose[1],
                        Math.toDegrees(pose[2]));
            }
            errorsInRow = 0;
            if (now - displayAt >= .25) {
                displayAt = now;
                telemetry.addData("Run", run());
                if (!reportError.isEmpty()) telemetry.addData("Report", reportError);
                telemetry.addData("Trace", trace == null ? "DISABLED" : trace.status);
                telemetry.addData("Phase", last.phase);
                telemetry.addData("Our cell", IsHiveReadyForShot.clusterName(hive.cluster()));
                telemetry.addData(
                        "Hive / ready",
                        checkingHive
                                ? hive.state(now) + " / " + hive.isHiveReadyForShot(now)
                                : "Skipped this phase");
                telemetry.addData(
                        "Hive height", "%.1f in (%d tags)", hive.lastHeightIn, hive.lastTagCount);
                telemetry.addData("Feed requested / LIVE", last.feed + " / " + "LIVE");
                telemetry.addData("Reason", last.reason);
                telemetry.addData(
                        "Camera", camera == null ? "none: " + cameraProblem : camera.status);
                telemetry.addData(
                        "Pose fwd / left / heading",
                        "%.1f cm / %.1f cm / %.1f deg",
                        pose[0] * 2.54,
                        pose[1] * 2.54,
                        Math.toDegrees(pose[2]));
                telemetry.addData("Time", now);
                telemetry.addData("Launcher measured", launcher.getVelocity());
                telemetry.update();
            }
        } catch (Exception ex) {
            if (matchSetup()) {
                recoverFrom(ex, now);
                return;
            }
            fault = ex.toString();
            if (auto != null) last = auto.stop(fault);
            zero();
            record("FAULT " + fault);
            traceSample(now, "FAULT", true);
        }
    }

    private void applyCommands(double now, double velocity) {
        double[] wheels = PollenFacing.wheelPowers(last.forward, last.strafe, last.turn);
        appliedLauncher = last.launcher;
        appliedIntake = last.intake;
        appliedAgitator = last.agitator;
        if (matchSetup()) clearJam(now);
        // v69: when shooting is done, brake the flywheel; the next volley cancels it at once.
        PollenHiveHardware.driveLauncher(
                launcher,
                appliedLauncher,
                run() == PollenHiveAuto.Run.MATCH
                        ? flywheelBrake.autoPower(now, appliedLauncher, velocity)
                        : flywheelBrake.power(now, appliedLauncher, velocity));
        String braked = flywheelBrake.note();
        if (braked != null) record("FLYWHEEL " + braked);
        intake.setPower(appliedIntake);
        agitator.setPower(appliedAgitator);
        if (drainer != null) {
            try {
                drainer.setPosition(last.drainerDown ? arm.down()
                        : arm.position(arm.up(), last.drainerShoot && appliedLauncher > 0));
            } catch (RuntimeException ex) {
                if (!matchSetup()) throw ex;
                record("WARNING drainer command failed, skipping pickup: " + ex);
                drainer = null;
                zero();
                auto.lostDrainer(now, lastPose[0], lastPose[1], lastPose[2]);
                return;
            }
        }
        for (int i = 0; i < 4; i++) {
            appliedWheels[i] = run() == PollenHiveAuto.Run.SHOT_ONLY ? 0 : wheels[i];
            drive[i].setPower(appliedWheels[i]);
        }
    }

    /**
     * v62: one bad hardware call must not end a match auto. Stop the motors for this loop and go
     * on; if the same step keeps failing, give it up and park.
     */
    private void recoverFrom(Exception ex, double now) {
        zero();
        note("loop error: " + ex);
        if (++errorsInRow < 5 || !autoStarted) return;
        errorsInRow = 0;
        try {
            auto.parkNow(now, "Repeated errors: " + ex, lastPose[0], lastPose[1], lastPose[2]);
        } catch (RuntimeException again) {
            note("park after errors failed: " + again);
        }
    }

    private void clearJam(double now) {
        jamClear.update(
                now,
                appliedAgitator,
                speedOf(agitator, appliedAgitator),
                appliedIntake,
                speedOf(intake, appliedIntake));
        appliedAgitator = jamClear.agitator;
        appliedIntake = jamClear.intake;
        String jam = jamClear.note();
        if (jam != null) record("WARNING " + jam);
    }

    private static double speedOf(DcMotor motor, double power) {
        return power > 0 && motor instanceof DcMotorEx
                ? PollenHiveHardware.velocity((DcMotorEx) motor)
                : 0;
    }

    /**
     * At most 10 Hz plus state/feed transitions, including travel, collection and DONE until driver
     * STOP.
     */
    private void traceSample(double now, String kind, boolean force) {
        if (trace == null || !trace.status.equals("open") || (!force && now - traceAt < .1)) return;
        traceAt = now;
        try {
            double battery = Double.NaN;
            for (VoltageSensor sensor : hardwareMap.voltageSensor)
                try {
                    double v = sensor.getVoltage();
                    if (v > 0 && (!Double.isFinite(battery) || v < battery)) battery = v;
                } catch (RuntimeException ignored) {
                }
            StringBuilder tags = new StringBuilder();
            IsHiveReadyForShot.Mount mount = IsHiveReadyForShot.Mount.from(cameraSettings);
            if (recentFrame != null)
                for (IsHiveReadyForShot.Tag t : recentFrame.tags)
                    if (t != null)
                        tags.append(
                                String.format(
                                        Locale.US,
                                        "%d:%.4f/%.4f/%.4f/h=%.2f;",
                                        t.id,
                                        t.x,
                                        t.y,
                                        t.z,
                                        mount.heightIn(t)));
            trace.row(
                    now,
                    force,
                    now,
                    System.currentTimeMillis(),
                    kind,
                    last == null ? "BLOCKED" : last.phase,
                    fault != null ? fault : last == null ? "" : last.reason,
                    last == null ? "" : last.decision,
                    2,
                    PollenOdometryHardware.status(pinpoint),
                    lastPose[0],
                    lastPose[1],
                    Math.toDegrees(lastPose[2]),
                    rawPose[0],
                    rawPose[1],
                    rawPose[2],
                    decisionVelocity,
                    last == null ? 0 : last.forward,
                    last == null ? 0 : last.strafe,
                    last == null ? 0 : last.turn,
                    java.util.Arrays.toString(appliedWheels),
                    last == null ? 0 : last.launcher,
                    appliedLauncher,
                    PollenHiveHardware.velocity(launcher),
                    appliedIntake,
                    appliedAgitator,
                    last != null && last.feed,
                    hive == null ? "UNKNOWN" : hive.state(now),
                    hive == null ? -1 : hive.cluster(),
                    hive == null ? "" : hive.reason,
                    recentFrame == null ? Double.NaN : recentFrame.stamp,
                    camera == null ? cameraProblem : camera.status,
                    tags.toString(),
                    battery,
                    PollenHiveHardware.launcherCurrent(launcher),
                    PollenHiveHardware.sample(drive[0]),
                    PollenHiveHardware.sample(drive[1]),
                    PollenHiveHardware.sample(drive[2]),
                    PollenHiveHardware.sample(drive[3]),
                    PollenHiveHardware.sample(launcher),
                    PollenHiveHardware.sample(intake),
                    PollenHiveHardware.sample(agitator),
                    drainer != null && last != null && last.drainerDown);
        } catch (RuntimeException ex) {
            reportError = "Trace sample failed: " + ex;
        }
    }

    private void record(String text) {
        try {
            if (reportFile != null) PollenHiveStore.appendReport(reportFile, clock.seconds(), text);
        } catch (Exception ex) {
            reportError = ex.toString();
        }
    }

    private static String join(String a, String b) {
        return a.isEmpty() ? b : b.isEmpty() ? a : a + ", " + b;
    }

    private static String nonEmpty(String s, String otherwise) {
        return s.isEmpty() ? otherwise : s;
    }

    /** Best effort stops every mapped device even if one disconnected device throws. */
    private void zero() {
        appliedWheels = new double[4];
        appliedLauncher = appliedIntake = appliedAgitator = 0;
        for (DcMotor m : drive)
            if (m != null)
                try {
                    m.setPower(0);
                } catch (RuntimeException ignored) {
                }
        for (DcMotor m : new DcMotor[] {launcher, intake, agitator})
            if (m != null)
                try {
                    m.setPower(0);
                } catch (RuntimeException ignored) {
                }
        if (drainer != null)
            try {
                drainer.setPosition(arm.up());
            } catch (RuntimeException ignored) {
            }
    }

    @Override
    public final void stop() {
        String before = last == null ? "before run" : last.phase + " " + last.reason;
        if (auto != null) last = auto.stop("Driver STOP");
        zero();
        record("STOP requested_by_driver previous=" + before);
        traceSample(clock.seconds(), "STOP", true);
        if (trace != null) trace.close();
        if (camera != null) camera.stop();
    }
}
