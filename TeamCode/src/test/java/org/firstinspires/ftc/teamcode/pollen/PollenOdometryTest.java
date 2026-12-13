package org.firstinspires.ftc.teamcode.pollen;

/** Test the controller and share a simple robot model with the route simulator. */
public final class PollenOdometryTest {
    private static int checks;

    private static void check(boolean ok, String what) {
        checks++;
        if (!ok) throw new AssertionError(what);
    }

    /** Simple robot on a field with the end wall at x = 0 behind it. Inches, radians. */
    static final class SimRobot {
        double speedInPerSec = 140 / 2.54;   // per unit power, forward
        double strafeEfficiency = 0.8;      // mecanum strafes slower than it drives
        double turnRadPerSec = 3.0;         // per unit turn power
        double yawPerStrafe = 0.08;         // unwanted rotation while strafing, rad/s per unit
        double lagSeconds = 0.10;           // velocity follows command with this time constant
        double wallAlignRadPerSecPerPower = 1.0; // how fast pushing into the wall squares it
        boolean stuck;                      // nothing moves (e.g. blocked by another robot)
        boolean cannotTurnInPlace;          // drives normally, but a turn in place does nothing (a corner against the wall)
        double leftLimit = Double.POSITIVE_INFINITY; // field y it cannot pass (an obstacle on its left)
        /** Starts with its FRONT to the wall and its back to the hive (heading about 180 deg):
         * then driving FORWARD pushes it into the wall, which squares it to 180 deg. */
        boolean frontToWall;
        double x, y, h, vf, vl, w;
        double ox, oy, oh;                  // where odometry was last zeroed

        void step(double forward, double strafe, double turn, boolean zeroOdometry, double dt) {
            if (zeroOdometry) { ox = x; oy = y; oh = h; }
            double a = dt / (lagSeconds + dt);
            vf += a * (forward * speedInPerSec - vf);
            vl += a * (-strafe * speedInPerSec * strafeEfficiency - vl);
            w += a * (-turn * turnRadPerSec + yawPerStrafe * strafe - w);
            if (stuck) { vf = vl = w = 0; return; }
            if (cannotTurnInPlace && turn != 0 && forward == 0 && strafe == 0) { vf = vl = w = 0; return; }
            double c = Math.cos(h), s = Math.sin(h);
            double nx = x + (c * vf - s * vl) * dt, ny = y + (s * vf + c * vl) * dt;
            if (nx < 0 && c * forward < 0) {
                // Pushed into the wall (either end of the robot, v58): it stops the robot and turns
                // it flat against itself.
                double off = PollenOdometryDrive.wrap(h - (c < 0 ? Math.PI : 0));
                double turnBy = Math.min(Math.abs(off), wallAlignRadPerSecPerPower * Math.abs(forward) * dt);
                h -= Math.signum(off) * turnBy;
                nx = 0;
                vf = 0;
                w = 0;
            }
            if (ny > leftLimit) { ny = leftLimit; vl = 0; }
            x = nx; y = ny; h += w * dt;
        }

        /** What the Pinpoint would report: pose relative to the last zero. */
        double[] odometry() {
            double dx = x - ox, dy = y - oy, c = Math.cos(-oh), s = Math.sin(-oh);
            return new double[] {c * dx - s * dy, s * dx + c * dy, PollenOdometryDrive.wrap(h - oh)};
        }
    }

    static void controller() {
        PollenOdometryDrive.Command far = PollenOdometryDrive.command(48, 0, 0.4, 0, 0, 0);
        check(Math.abs(far.forward - 0.4) < 1e-9 && far.strafe == 0 && far.turn == 0, "far ahead: full forward power");
        check(far.inchesToGo == 48 && far.driving(), "far ahead: 48 in to go, and driving");
        PollenOdometryDrive.Command left = PollenOdometryDrive.command(0, 48, 0.4, 0, 0, 0);
        check(Math.abs(left.strafe + 0.4) < 1e-9, "target to the left: strafe is negative (strafe + is right)");
        // Robot turned 90 deg counterclockwise: a field-forward target is to its RIGHT.
        PollenOdometryDrive.Command turned = PollenOdometryDrive.command(48, 0, 0.4, 0, 0, Math.PI / 2);
        check(Math.abs(turned.forward) < 1e-9 && turned.strafe > 0.39, "rotated robot strafes right toward field-forward target");
        check(turned.turn == PollenOdometryDrive.MAX_TURN, "rotated CCW: turns clockwise (capped)");
        PollenOdometryDrive.Command ccw = PollenOdometryDrive.command(48, 0, 0.4, 0, 0, Math.toRadians(5));
        check(ccw.turn > 0 && ccw.turn < 0.1, "5 deg CCW: small clockwise correction");
        PollenOdometryDrive.Command near = PollenOdometryDrive.command(1, 0, 0.4, 0, 0, 0);
        check(Math.abs(near.forward - 0.2) < 1e-9, "1 in out: slowed to 0.2");
        PollenOdometryDrive.Command nearer = PollenOdometryDrive.command(0.6, 0, 0.4, 0, 0, 0);
        check(Math.abs(nearer.forward - Math.max(PollenOdometryDrive.MIN_POWER, 0.2 * Math.sqrt(0.6))) < 1e-9,
                "just outside tolerance: never below the minimum power");
        PollenOdometryDrive.Command done = PollenOdometryDrive.command(0.3, 0.2, 0.4, 0, 0, 0.1);
        check(done.forward == 0 && done.strafe == 0 && done.turn == 0 && !done.driving(), "inside tolerance: all zero");
        check(Math.abs(done.inchesToGo - Math.hypot(0.3, 0.2)) < 1e-9, "inside tolerance: still reports the distance left");
        // Moving at 40 in/s, 3 in out: it will coast there within the look-ahead, so power is cut.
        PollenOdometryDrive.Command coasting = PollenOdometryDrive.command(3, 0, 0.4, 0, 0, 0, 40, 0);
        check(!coasting.driving() && coasting.inchesToGo == 3, "coasting up to the end point: no power, 3 in to go");
        double[] end = PollenOdometryDrive.legEnd(0, 0, 2.54 * 10, 90);
        check(Math.abs(end[0]) < 1e-9 && Math.abs(end[1] - 10) < 1e-9, "leg at +90 deg ends to the left");
        check(PollenOdometryDrive.timeoutSeconds(100, .25) > PollenOdometryDrive.plannedSeconds(100, .25),
                "give-up time exceeds the plan");
    }

    private static void driverRecovery() {
        PollenDriverPose pose = new PollenDriverPose();
        check(pose.update(0, "READY", 1, 2, 3.13) == null, "Normal start");
        pose.update(.1, "READY", 1, 2, -3.13);
        check(Math.abs(pose.turnRate) < .3, "Wrap at half a turn");
        pose.hive.see(.1, 1, 2, 0, 0, new PollenHiveAim.Bearing(34, 4, 0, 50));
        check(pose.hive.known(), "Saw a cell");
        check(pose.unavailable(.2, "READ ERROR").contains("lost"), "Report failure");
        check(!pose.hive.known() && Double.isNaN(pose.heading), "Forget the old reference");
        check(!pose.shouldRead(.4) && pose.shouldRead(.45), "Rate limit failed reads");
        check(pose.update(.45, "CALIBRATING", 0, 0, 0) == null, "No duplicate warning");
        check(pose.update(.8, "READY", Double.NaN, 0, 0) == null && Double.isNaN(pose.x),
                "Invalid position cannot restore aim");
        check(pose.update(1.1, "READY", 9, 0, 1).contains("back"), "Report recovery");
        check(pose.turnRate == 0 && pose.x == 9 && !pose.hive.known(), "Fresh pose and no false spin");
        check(pose.update(1.2, "READY", 9, 0, 1.1) == null, "One recovery event");
        check(Math.abs(pose.turnRate - 1) < 1e-8, "Turn rate resumes");
    }

    public static void main(String[] args) {
        driverRecovery();
        controller();
        double[] wheels = PollenFacing.mix(1, 1, 1);
        check(wheels[0] == 1 && wheels[1] == -1.0/3 && wheels[2] == 1.0/3 && wheels[3] == 1.0/3, "wheel order and normalization");
        check(PollenFacing.routePose(1, 2, .1, true)[1] == -2, "reverse mounting");
    }
}
