package org.firstinspires.ftc.teamcode.pollen;

/** Which way the robot faces at the start of autonomous, and how a route becomes the real
 * robot's directions. Pure Java, no hardware, so it is tested on a computer.
 *
 * Every route is WRITTEN as if the robot faced the hive: forward = toward the hive, left = left
 * as seen from the start spot looking at the hive, "square to the wall" = push toward the end
 * wall. These "route directions" are what the INIT menus, leg angles, leg end points, the time
 * budget, the field-route checker and the robot log use.
 *
 * pollen-odo-v11 to pollen-hive-v57: the topspin launcher shot out of the robot's BACK, so the
 * robot started FRONT flat against the end wall, BACK to the hive (START_BACK_TO_HIVE = true).
 * pollen-hive-v58 (Dec 11 2026): the robot has a TURRET fixed facing forward
 * (zip-tied since v65; no code moves it), shooting out of the robot's FRONT, with the Limelight on top of the turret and
 * the intake also on the front. The robot starts BACK flat against the end wall, FRONT to the hive,
 * so route directions and the robot's own directions are the same again.
 * With START_BACK_TO_HIVE = true the robot's own forward is the route's backward and its own left is
 * the route's right. Clockwise is still clockwise (turning the robot around does not change which
 * way it spins), so turns and headings stay the same either way.
 *
 * Every autonomous OpMode uses this in exactly two places:
 *   1. READ: the odometry pose goes through routePose() before the sequence sees it.
 *   2. ACT:  the sequence's output goes through wheelPowers() on its way to the drive motors.
 * Nothing else knows which way the robot faces. To go back to a launcher on the front, set
 * START_BACK_TO_HIVE to false (and change the placement in the drive-team guides).
 */
public final class PollenFacing {
    private PollenFacing() { }

    /** true: the robot starts with its front against the end wall and its back (the launcher) to
     * the hive. false: the old robot, back against the wall and front (launcher) to the hive. */
    public static final boolean START_BACK_TO_HIVE = false;

    /** true: the intake is on the same end as the shot, so at the start it faces the hive (v58: the
     * turret robot). Collection drives intake-first toward the end wall, so the hive autos turn the
     * robot around for it (COLLECT_HEADING_RAD). false: the intake is on the other end. */
    public static final boolean INTAKE_ON_SHOOTING_END = true;

    /** Route heading (radians) the robot collects at: the intake points toward the end wall. 0 when
     * the intake faces the wall from the start (v11-v57), PI when it faces the hive (v58). Every
     * collection plan is written intake-forward (PollenCollectionSequence), so only this changes. */
    public static final double COLLECT_HEADING_RAD = collectHeading(INTAKE_ON_SHOOTING_END);

    /** Every auto starts with its shooting end toward the hive, so the intake faces the end wall
     * exactly when it is on the other end; otherwise the robot must turn around to collect. */
    public static double collectHeading(boolean intakeOnShootingEnd) {
        return intakeOnShootingEnd ? Math.PI : 0;
    }

    /** The robot must turn around before collecting and after (v58). */
    public static boolean turnsToCollect() { return COLLECT_HEADING_RAD != 0; }

    /** Odometry pose (inches, radians, from the last zero, in the robot's OWN directions: x
     * forward, y left, heading counterclockwise) to route directions {x, y, heading}. */
    public static double[] routePose(double x, double y, double heading) {
        return routePose(x, y, heading, START_BACK_TO_HIVE);
    }

    public static double[] routePose(double x, double y, double heading, boolean backToHive) {
        return backToHive ? new double[] {flip(x), flip(y), heading} : new double[] {x, y, heading};
    }
    /** Express a physical forward command (intake first) in the match controller's route convention. */
    public static double routeForwardFromRobot(double forward) {
        return START_BACK_TO_HIVE ? flip(forward) : forward;
    }

    /** Same conversion for the experimental hive controller's robot-relative commands. */
    public static double[] wheelPowers(double forward, double strafe, double turn) {
        return mix(START_BACK_TO_HIVE ? flip(forward) : forward,
                START_BACK_TO_HIVE ? flip(strafe) : strafe, turn);
    }

    /** The same mixer for powers in the robot's own directions (forward +, strafe + = right,
     * turn + = clockwise). PollenFacing uses it to drive a robot that starts with its back to the hive. */
    public static double[] mix(double forward, double strafe, double turn) {
        double[] powers = {forward + strafe + turn,
                forward - strafe - turn,
                forward - strafe + turn,
                forward + strafe - turn};
        double max = 1;
        for (double power : powers) max = Math.max(max, Math.abs(power));
        for (int i = 0; i < powers.length; i++) powers[i] /= max;
        return powers;
    }

    /** For the INIT screens and the robot log. */
    public static String placement() {
        return START_BACK_TO_HIVE ? "FRONT flat against the end wall, BACK (launcher) to the hive"
                : "BACK flat against the end wall, FRONT (turret, intake) to the hive";
    }

    /** What wall squaring does, in the robot's own directions. */
    public static String squareMove() {
        return START_BACK_TO_HIVE ? "drive FORWARD into the end wall" : "back into the end wall";
    }

    /** Which way the robot itself moves when a route goes "forward" (toward the hive). */
    public static String routeForward() {
        return START_BACK_TO_HIVE ? "BACKWARD (launcher end first)" : "FORWARD (turret end first)";
    }

    /** For the robot log's START line. */
    public static String logName() {
        return START_BACK_TO_HIVE ? "back-to-hive" : "front-to-hive";
    }

    /** -v, but never -0.0 (which would print as "-0.00" on the screen and in the log). */
    private static double flip(double v) {
        return v == 0 ? 0 : -v;
    }
}
