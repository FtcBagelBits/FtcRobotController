package org.firstinspires.ftc.teamcode.pollen;

/** The INIT check for a gyro that creeps while the robot stands still. */
public final class PollenGyroDriftTest {
    private static int checks;
    private static void check(boolean ok, String message) { checks++; if (!ok) throw new AssertionError(message); }
    /** Seconds until it reports drift, or NaN. Heading = rate x time + wobble x sin. */
    private static double run(double degPerS, double wobbleDeg, double wobbleHz, double seconds) {
        PollenGyroDrift d = new PollenGyroDrift();
        for (double t = 0; t <= seconds; t += .03) {
            double deg = degPerS * t + wobbleDeg * Math.sin(2 * Math.PI * wobbleHz * t);
            if (d.update(t, PollenOdometryDrive.wrap(Math.toRadians(deg)))) return t;
        }
        return Double.NaN;
    }
    /** 2026-12-11: 1 in off the spot, 14 deg short of the turn, and the weak push back moves nothing. */
    private static void stuckRecentering() {
        PollenHiveMotion m = new PollenHiveMotion(new PollenHiveRoute.Node[]{
                new PollenHiveRoute.Node("TURN", 0, 0, 180, .6, true, false, 0)});
        double h = Math.toRadians(165.5), done = Double.NaN;
        for (int i = 0; i < 400 && Double.isNaN(done); i++) {
            double t = i * .02;
            double y = t < .2 ? 1.05 : .98; // never closer: only a turn command moves this robot
            PollenHiveMotion.Output o = m.tick(t, 0, y, h);
            check(o.fault == null, "Stuck turn must not time out: " + o.fault);
            if (o.done) done = t;
            if (Math.abs(o.turn) >= .12) h -= Math.signum(o.turn) * Math.toRadians(2);
        }
        check(done < 1.5, "Turns on when the push back does not move the robot, done at " + done);
    }
    public static void main(String[] args) {
        stuckRecentering();
        check(run(3.9, .05, 3, 5) < 2, "The 2026-12-11 drift is found within 2 s");
        check(run(-3.9, .05, 3, 5) < 2, "Drift the other way");
        check(run(60, 0, 1, 200) < 2, "Wraps through 180 degrees");
        check(Double.isNaN(run(0, .05, 3, 60)), "A still robot never recalibrates");
        check(Double.isNaN(run(.1, .05, 3, 60)), "Normal slow creep never recalibrates");
        check(Double.isNaN(run(0, 10, .4, 60)), "A robot turned back and forth by hand is not drift");
        PollenGyroDrift d = new PollenGyroDrift();
        for (double t = 0; t < 1.4; t += .03) d.update(t, Math.toRadians(4 * t));
        d.reset();
        for (double t = 1.4; t < 2.8; t += .03) check(!d.update(t, Math.toRadians(4 * t)), "Starts over after a calibration");
        check(!d.update(3, Double.NaN), "Bad reading");
        System.out.println("PASS PollenGyroDriftTest: " + checks + " checks");
    }
}
