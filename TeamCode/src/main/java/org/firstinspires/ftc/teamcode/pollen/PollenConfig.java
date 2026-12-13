package org.firstinspires.ftc.teamcode.pollen;

/** Shared drive mapping and Option A defaults. INIT controls allow tuning without rebuilding. */
public final class PollenConfig {
    private PollenConfig() { }

    /** Shown in INIT by every Pollen and Odo autonomous mode and by PollenBot TeleOp, and written to
     * the robot log at START. Change it whenever the Pollen code changes. */
    public static final String BUILD = "pollen-hive-v84";
    /** Where Circle (TeleOp) and Beta Primary Shooter - Angled Left aim: this many inches LEFT of
     * the middle of our hive cell (negative = right). The robot shoots a little left and a miss
     * left of center costs more (drive team, 2026-11-19), so the default aimed 2 in right.
     * v72: 2 in LEFT, drive team 2026-12-11, with the new launcher. */
    public static final double AIM_TARGET_LEFT_IN = 2.0, AIM_TARGET_STEP_IN = .5, AIM_TARGET_MAX_IN = 12;

    // Hive camera and hive-auto numbers (with their defaults): PollenHiveSettings.

    /** Autonomous launcher speed in encoder ticks per second: the default in every hive and Odo
     * auto (the INIT menus can change it). The encoder counts 28 ticks per turn, so
     * 1060 ticks/s = 1060 / 28 x 60 = 2271 RPM. v49: 1140 (was 1180), drive team 2026-11-21.
     * v58: 1060, drive team 2026-12-11: the turret's flywheel got significant added weight for
     * consistency. v69: 1100, drive team 2026-12-11.
     * v70: 1040. The old gains held the wheel about 5 % low, so a 1100 target really shot at about 1040;
     * the new gains (PollenLauncherPidf) reach the target. The first ball should leave as before.
     * v72: 1060 in the autos, drive team 2026-12-11; TeleOp and Circle stay at 1040. */
    public static final int LAUNCHER_TARGET_VELOCITY = 1060;
    /** v78: every PRIMARY auto (hive, Odo and Timed) shoots at 1000, v80: 1020, drive team 2026-12-12. The
     * secondary and supporting autos stay at LAUNCHER_TARGET_VELOCITY, TeleOp at its own 1040. */
    public static final int PRIMARY_LAUNCHER_TARGET_VELOCITY = 1020;
    /** TeleOp launcher speed: the default in PollenBot TeleOp and Calibration Launcher. v50 kept
     * 1180 when the autos moved to 1140; v51: 1160 (2486 RPM), drive team 2026-11-21.
     * v58: 1060, the same as the autos (weighted turret flywheel, drive team 2026-12-11).
     * v69: 1100, v70: 1040. */
    public static final int TELEOP_LAUNCHER_TARGET_VELOCITY = 1040;
    /*
     * CIRCLE SHOT (v55, TeleOp): Circle aims, then shoots at a flywheel speed set by distance:
     *     speed = base + ticks-per-inch x (camera distance - base distance), between 900 and 1600:
     * faster when farther than the base distance, slower when closer.
     * All four are TeleOp INIT rows; these are the defaults. ONLY THE BASE POINT IS MEASURED:
     *  - Base = the autos' speed. 1140 ticks/s scored from both Beta angled spots (drive team,
     *    meet 2) with the old launcher; v58 1060, v69 1100, v70 1040 for the weighted turret flywheel.
     *  - v71: base = the TeleOp (R1) speed, base distance 50 in, where R1 is normally shot from. With
     *    40 in, Circle asked for 1124 at 50 in, and with the v70 gains the wheel really got there: far too long.
     *  - The old base distance, 40 in: the Beta spots (8 in off the wall, 10.5 in to the side) are 39.0 in
     *    from the launcher to the aim point by field geometry, and the 2026-11-19 Calibration Hive
     *    Aim runs show the Limelight reading 0.5-1 in more than geometry at that range (4 tags).
     *  - 8 ticks/s per inch is a GUESS between two estimates: a drag-free shot at a fixed angle
     *    needs speed in proportion to the square root of distance (about 14 per inch at 40 in), and
     *    the old 1180 wall shot (camera about 50 in) scored, which is only 4 per inch. Calibrate it
     *    by shooting from 50 and 60 in and raising or lowering this row (POLLEN_ROBOT_BEHAVIOR.md).
     *  - Feed 3.0 s: the autos' volley. 0 turns the shot off (Circle only aims, as before v55).
     */
    public static final double CIRCLE_BASE_TPS = TELEOP_LAUNCHER_TARGET_VELOCITY, CIRCLE_BASE_DISTANCE_IN = 50,
            CIRCLE_TICKS_PER_IN = 8, CIRCLE_FEED_SECONDS = 3.0;
    /** The launcher (and the Limelight over it) is about this far from the robot's center toward the
     * launcher end. ESTIMATE, not measured (18 in robot, launcher near its back edge); used only to
     * turn odometry into a camera-like distance when the camera cannot see the hive.
     * v58: the turret (Limelight on top) is the launcher now; where it sits front-to-back has not been
     * measured either, so this estimate is kept. Measure the turret's pivot from the robot's center. */
    public static final double LAUNCHER_FORWARD_OF_CENTER_IN = 7;
    // TURRET (v65): zip-tied facing the robot's front. No code moves it. Circle turns the whole robot.

    /** The longest the launcher runs alone before feeding starts, in auto, TeleOp and
     * LauncherTest (team-measured). Feeding starts sooner if the launcher is already up to
     * speed: see PollenFeedRule. */
    public static final double LAUNCHER_SPINUP_SECONDS = 3.0;
    /** Agitator power while feeding the launcher, in auto and TeleOp. It replaced a windmill
     * servo that ran at full power while shooting; half power can stall the hopper. */
    public static final double AGITATOR_FEED_POWER = 1.0;
    /** v83: primary match autos while driving to park: intake backwards, agitator gently forwards.
     * INIT row "Reverse intake while parking" (v84), default ON. */
    public static final double PARK_INTAKE_POWER = -1.0, PARK_AGITATOR_POWER = .25;
    /** v67: TeleOp agitator power at full right trigger while NOT feeding (it was 0.5). At 0.5 it pushed
     * balls past the flywheel during intake. INIT row in PollenBot; 0 = the agitator stays off. */
    public static final double AGITATOR_INTAKE_POWER = .25, AGITATOR_INTAKE_MAX = .5;
    /** The launcher counts as "up to speed" at this fraction of its target (998 of the 1040 target in v70; 1094 of the
     * 1140 target; originally 1200 of 1250, the StarterBot check). Feeding starts at that speed
     * or after the spin-up time, whichever comes first, so a bad encoder reading can never stop
     * the feed. The rule itself is in PollenFeedRule. */
    public static final double LAUNCHER_READY_FRACTION = 0.96;
    /** TeleOp and LauncherTest: hold L1 to run the launcher BACKWARDS this fast and push a
     * jammed ball back out. 300 RPM = 300 x 28 / 60 = 140 ticks per second. */
    public static final int LAUNCHER_REVERSE_VELOCITY = 140;
    /** TeleOp and LauncherTest: while feeding, this much is added to the intake power from the
     * triggers, so the intake keeps pushing balls toward the launcher. */
    public static final double INTAKE_FEED_BOOST = 0.5;

    /** Full inward intake while autonomous is driving, feeding, or actively collecting. */
    static double autoIntakePower(double forward, double strafe, double turn, boolean handlingPollen) {
        return forward != 0 || strafe != 0 || turn != 0 || handlingPollen ? 1 : 0;
    }

    // Device names in the active PollenBot hardware configuration.
    public static final String[] DRIVE_NAMES = {"frontLeft", "frontRight", "backLeft", "backRight"};
    // Matches the current PollenBot TeleOp and the tested autonomous drivetrain.
    public static final boolean[] DRIVE_REVERSED = {
            true, false, false, true
    };

    public static final double START_DELAY_SECONDS = 0.0; // default; Park can override during INIT
    public static final double TOTAL_TIME_LIMIT = 27.0; // local guard, not a rule claim
    public static final double DEFAULT_PARK_MARGIN = 1.0, PARK_MARGIN_STEP = .5, MAX_PARK_MARGIN = 10;

    // Option A uses timed forward movement; retain the tested defaults.
    // The two manually mirrored start poses use this same forward-only route.
    public static final double PARK_FORWARD_SECONDS = 2;
    public static final double PARK_FORWARD_POWER = 0.20;

    // Positive drive axes = forward/right/clockwise, in route directions (as if facing the hive:
    // PollenFacing turns them around for a robot that starts with its back to the hive).
    // Start pose is set by humans.
    public static PollenSequence.Step[] parkRoute() {
        return parkRoute(PARK_FORWARD_SECONDS, PARK_FORWARD_POWER);
    }

    public static final double PARK_HOLD_SECONDS = 0.5;

    /** Snapshot of the settings selected before START. */
    public static PollenSequence.Step[] parkRoute(double seconds, double power) {
        return new PollenSequence.Step[] {
                PollenSequence.Step.drive("DRIVE TO PARK", seconds, power, 0, 0),
                PollenSequence.Step.drive("PARK / HOLD", PARK_HOLD_SECONDS, 0, 0, 0)
        };
    }

}
