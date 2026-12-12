package org.firstinspires.ftc.teamcode.pollen;

/** Circle shot (v55): the distance-to-speed rule, the spin/aim/feed sequence, and the odometry
 * fallback (PollenHiveAnchor) that aims and measures when the camera cannot see the cell.
 * Simulated; not a field check: the speed slope itself still needs shots on the field. */
public final class PollenCircleShotTest {
    private static int checks;
    private static void check(boolean ok, String why) { checks++; if (!ok) throw new AssertionError(why); }
    private static void near(double actual, double expected, double tol, String why) {
        check(Math.abs(actual - expected) <= tol, why + ": expected " + expected + ", got " + actual);
    }

    public static void main(String[] args) {
        speed();
        sequence();
        anchor();
        anchorAim();
        System.out.println("PollenCircleShotTest passed " + checks + " checks");
    }

    private static void speed() {
        double b = PollenConfig.CIRCLE_BASE_TPS, d0 = PollenConfig.CIRCLE_BASE_DISTANCE_IN, k = PollenConfig.CIRCLE_TICKS_PER_IN;
        near(b, 1100, 0, "base is the autos' 1100 (v69)");
        near(PollenCircleShot.speedFor(d0, b, d0, k), 1100, 1e-9, "the Beta distance gets exactly the base speed");
        near(PollenCircleShot.speedFor(50, b, d0, k), 1180, 1e-9, "10 in farther: +80 at 8 per inch");
        near(PollenCircleShot.speedFor(60, b, d0, k), 1260, 1e-9, "20 in farther: +160");
        near(PollenCircleShot.speedFor(30, b, d0, k), 1020, 1e-9, "10 in closer: -80 (slower when close)");
        near(PollenCircleShot.speedFor(35, b, d0, k), 1060, 1e-9, "5 in closer: -40");
        near(PollenCircleShot.speedFor(0, b, d0, k), PollenCircleShot.MIN_TPS, 0, "never below MIN_TPS");
        near(PollenCircleShot.speedFor(30, 700, d0, k), 700, 1e-9, "a base set below the floor becomes the floor");
        near(PollenCircleShot.speedFor(Double.NaN, b, d0, k), 1100, 0, "unknown distance: base");
        near(PollenCircleShot.speedFor(500, b, d0, k), PollenCircleShot.speedFor(PollenCircleShot.MAX_DISTANCE_IN, b, d0, k), 1e-9,
                "absurd distances count as the maximum distance");
        near(PollenCircleShot.speedFor(100, b, d0, 40), PollenCircleShot.MAX_TPS, 0, "never above MAX_TPS");
        near(PollenCircleShot.speedFor(70, b, d0, 0), 1100, 0, "slope 0 = fixed base speed everywhere");
    }

    private static void sequence() {
        PollenCircleShot s = new PollenCircleShot(1140, 40, 8, 3, 3);
        check(s.enabled() && !s.active() && s.launcherTarget() == 0, "idle until Circle");
        check(s.start(0, Double.NaN, "none").startsWith("SHOT_START"), "start event");
        near(s.launcherTarget(), 1140, 0, "flywheel goes to base at once, before any distance");
        check(s.phase() == PollenCircleShot.Phase.AIMING && !s.feeding(), "aiming, not feeding");
        check(s.tick(.5, 1140) == null && !s.feeding(), "never feeds while the aim is still turning");
        String e = s.aimDone(.8, true, 55, "camera");
        check(e.contains("target_tps=1260") && e.contains("source=camera"), "aim done sets the distance speed: " + e);
        check(s.tick(.9, 1150) == null, "1150 is more than 4% below 1260: wait");
        check(s.tick(1.0, 1330) == null, "more than 4% above: wait too (over-fast shoots long)");
        e = s.tick(1.2, 1250);
        check(e != null && e.contains("by=up_to_speed") && s.feeding(), "feeds within the band: " + e);
        check(s.tick(4.1, 1200) == null && s.feeding(), "feeds for the whole feed time");
        e = s.tick(4.2, 1200);
        check(e != null && e.startsWith("SHOT_DONE") && !s.active() && s.launcherTarget() == 0, "done after 3 s, flywheel off");

        PollenCircleShot t = new PollenCircleShot(1140, 40, 8, 3, 2);
        t.start(0, 45, "odometry");
        near(t.launcherTarget(), 1180, 1e-9, "a distance at the press raises the target right away");
        t.aimDone(1, true, Double.NaN, "none");
        near(t.launcherTarget(), 1180, 1e-9, "no new distance after the aim: the first one stands");
        check(t.tick(2.9, Double.NaN) == null, "no encoder: wait for the spin-up timer");
        check(t.tick(3.0, Double.NaN).contains("by=spinup_timer"), "the spin-up timer backup feeds (PollenFeedRule)");
        check(t.cancel(3.1, "driver_r1").contains("phase=FEEDING") && !t.active(), "R1 cancels even while feeding");
        check(t.cancel(3.2, "again") == null, "cancel when idle says nothing");

        PollenCircleShot u = new PollenCircleShot(1140, 40, 8, 3, 3);
        u.start(0, 40, "camera");
        check(u.aimDone(3, false, 40, "camera").contains("aim_not_settled") && !u.active(), "an aim that missed does not shoot");

        PollenCircleShot off = new PollenCircleShot(1140, 40, 8, 0, 3);
        check(off.start(0, 50, "camera") == null && !off.active() && off.launcherTarget() == 0, "feed 0 = aim only, no flywheel");
    }

    /** The cell point learned from the camera gives back the camera's own distance and bearing. */
    private static void anchor() {
        PollenHiveAnchor a = new PollenHiveAnchor();
        check(a.fix(0, 0, 0) == null && !a.known(), "nothing known before the camera sees a cell");
        double x = 5, y = -3, h = Math.toRadians(20);
        // Camera: cell 34, 52 in away, 12 deg to the right of the launcher line.
        PollenHiveAim.Bearing b = bearing(34, 12, 52);
        check(a.see(1, x, y, h, 0, b), "a still robot's frame is used");
        PollenHiveAnchor.Fix f = a.fix(1, x, y);
        near(f.distanceIn, 52, .7, "odometry distance from the same spot matches the camera (launcher turns about the center)");
        // Turning by the camera's bearing about the center points the launcher line at the cell.
        near(Math.toDegrees(PollenOdometryDrive.wrap(f.headingRad - (h - Math.toRadians(12)))), 0, 2,
                "odometry aim heading is about the camera's (center vs launcher pivot)");
        check(!a.see(1.02, x, y, h, Math.toRadians(90), bearing(34, 0, 10)), "frames during a fast turn are ignored");
        check(!a.see(1.04, x + 2, y, h, 0, bearing(34, 0, 10)), "frames while driving fast (100 in/s) are ignored");
        near(a.fix(1.04, x, y).distanceIn, 52, .7, "ignored frames do not move the cell");
        // After driving 20 in straight back from the hive, odometry alone knows the cell is farther.
        double back = 20;
        double bx = x - back * Math.cos(f.headingRad), by = y - back * Math.sin(f.headingRad);
        near(a.fix(5, bx, by).distanceIn, f.distanceIn + back, 1, "driving away by odometry adds the driven distance");
        // A second cell, nearer: the nearest one is the answer.
        a.see(10, x, y, h, 0, bearing(30, -40, 30));
        check(a.fix(10, x, y).cell == 30, "the nearest known cell is chosen");
    }

    /** A robot that cannot see the hive turns to the anchor heading with the normal aim controller. */
    private static void anchorAim() {
        PollenHiveAnchor a = new PollenHiveAnchor();
        a.see(0, 0, 0, 0, 0, bearing(34, 0, 45)); // straight ahead, 45 in
        double h = Math.toRadians(70); // driver turned away; the camera sees nothing now
        PollenHiveAnchor.Fix f = a.fix(1, 0, 0);
        PollenHiveAim aim = new PollenHiveAim();
        String e = aim.startAnchor(1, h, f.headingRad, "test");
        check(e.startsWith("AIM_START n=1 source=ANCHOR") && aim.active(), "anchor aim starts: " + e);
        double w = 0, dt = .02;
        for (int i = 1; i <= 400 && aim.active(); i++) {
            PollenHiveAim.Output o = aim.tick(1 + i * dt, h, w, null, 99, PollenHiveTest.M);
            double p = Math.abs(o.turn) >= .08 ? o.turn : 0; // stiction
            w = -p * 4; // clockwise power = heading falls
            h += w * dt;
        }
        check(!aim.active() && "done".equals(aim.finishReason()), "anchor aim settles: " + aim.finishReason());
        near(Math.toDegrees(PollenOdometryDrive.wrap(h - f.headingRad)), 0, PollenHiveAim.TOLERANCE_DEG + .1, "ends on the anchor heading");
        near(aim.finishOffDeg(), Math.toDegrees(PollenOdometryDrive.wrap(h - f.headingRad)), 1e-9, "finish offset reported");
        check(aim.startAnchor(2, Double.NaN, 0, "x").startsWith("AIM_REFUSED") && !aim.active(), "no heading: refused");
    }

    private static PollenHiveAim.Bearing bearing(int cell, double degreesRight, double distanceIn) {
        // Same shape as PollenHiveAim.bearing(): 4 tags, + = right.
        IsHiveReadyForShot.Mount m = PollenHiveTest.M;
        double r = Math.toRadians(degreesRight);
        double side = distanceIn * Math.sin(r), fwd = distanceIn * Math.cos(r);
        IsHiveReadyForShot.Frame f = new IsHiveReadyForShot.Frame(1,
                PollenHiveTest.tag(cell, 49.7, side - 2.3, fwd, m), PollenHiveTest.tag(cell + 1, 49.7, side + 2.3, fwd, m));
        PollenHiveAim.Bearing b = PollenHiveAim.bearing(f, m, 0, new int[] {cell});
        check(b != null && Math.abs(b.degrees - degreesRight) < .5 && Math.abs(b.distanceIn - distanceIn) < .5,
                "test bearing helper reproduces the requested bearing");
        return b;
    }
}
