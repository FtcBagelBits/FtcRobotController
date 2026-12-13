package org.firstinspires.ftc.teamcode.pollen;

/** Shared drive mapping and mechanism defaults. INIT controls allow tuning without rebuilding. */
public final class PollenConfig {
    private PollenConfig() { }

    /** Shown at INIT and recorded at START. Change when robot behavior changes. */
    public static final String BUILD = "pollen-hive-v88";
    /** Circle and autonomous aim this far left of our cell center. Negative means right. */
    public static final double AIM_TARGET_LEFT_IN = 2.0, AIM_TARGET_STEP_IN = .5, AIM_TARGET_MAX_IN = 12;

    // Hive camera and hive-auto numbers (with their defaults): PollenHiveSettings.

    /** R1 and Calibration Launcher use ticks per second. Match speeds live in PollenHiveSettings. */
    public static final int TELEOP_LAUNCHER_TARGET_VELOCITY = 1040;
    /** Circle starts at the R1 speed at 50 inches and adds speed for each extra inch.
     * The slope is an estimate. Use shot marks and the downloaded chart to check it.
     * Set the feed time to zero in INIT to practice aiming only. */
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
    /** Below this speed collection may run the agitator. Recheck after the rebuild. */
    public static final double DRAIN_FLYWHEEL_SLOW_TPS = 300;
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

    // Device names in the active PollenBot hardware configuration.
    public static final String INTAKE = "intake", AGITATOR = "agitator", LAUNCHER = "pollenLauncher";
    public static final String[] DRIVE_NAMES = {"frontLeft", "frontRight", "backLeft", "backRight"};
    // Matches the current PollenBot TeleOp and the tested autonomous drivetrain.
    public static final boolean[] DRIVE_REVERSED = {
            true, false, false, true
    };

}
