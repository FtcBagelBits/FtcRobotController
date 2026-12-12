package org.firstinspires.ftc.teamcode.pollen;

import java.util.Locale;
import java.util.Properties;

/** v62: a match auto never just stops. Replays the two 2026-12-11 failures and injects trouble at
 * every moment of both match autos. Simulated robot, not robot validation. */
public final class PollenHiveRecoveryTest {
    private static int checks;
    private static void check(boolean ok, String why) { checks++; if (!ok) throw new AssertionError(why); }
    private static final double STEP = .02;
    /** Fitted to both 2026-12-11 primary traces: the tracked point sits this far from the point the
     * robot really turns about (inches forward, left), so a turn in place slides it. */
    private static final double[] FIELD_ARM = {-.79, .35};

    private enum Trouble { NONE, BLOCKED, NO_POSITION, LOOP_GAP, BUMP, NO_TURN }
    private static final class Result {
        boolean parked, braked; double endOff, worstTurnOff; int feeds; String log = "", reason = ""; double doneAt = Double.NaN;
    }

    private static Result run(boolean secondary, double[] arm, Trouble trouble, double from, double seconds, double launcherFraction) {
        PollenHiveRoute c = PollenRoutePlan.route(secondary ? "secondary-angled" : "primary-angled");
        PollenHiveAuto a = new PollenHiveAuto(c, new IsHiveReadyForShot(PollenHiveTest.M, IsHiveReadyForShot.allowedCells(secondary, 1)[0]));
        a.start(0);
        PollenOdometryTest.SimRobot r = new PollenOdometryTest.SimRobot();
        if (!secondary) r.leftLimit = PollenFieldGeometry.END_WALL_INCHES - 9 + PollenFieldGeometry.PRIMARY_START_X_INCHES;
        PollenHiveRoute.Node[] park = c.collectionPark();
        PollenHiveRoute.Node slot = park[park.length - 1];
        Result result = new Result();
        PollenHiveAuto.Output o = null;
        PollenFlywheelBrake brake = new PollenFlywheelBrake();
        boolean bumped = false, fedBefore = false, gapDone = false;
        double wheel = 0, turnX = 0, turnY = 0;
        String last = "";
        for (int i = 1; i <= 1501; i++) {
            double t = i * STEP;
            boolean now = t >= from && t < from + seconds;
            r.stuck = trouble == Trouble.BLOCKED && now;
            r.cannotTurnInPlace = trouble == Trouble.NO_TURN && now;
            if (trouble == Trouble.BUMP && now && !bumped) { bumped = true; r.x += 3; r.y -= 3; r.h += Math.toRadians(25); }
            if (trouble == Trouble.LOOP_GAP && now && !gapDone) {
                // The wheels keep their last command while the loop is stalled.
                for (int k = 0; k < (int) (.4 / STEP); k++) { if (o != null) r.step(o.forward, o.strafe, o.turn, false, STEP); i++; }
                gapDone = true; t = i * STEP;
            }
            double cos = Math.cos(r.h), sin = Math.sin(r.h);
            double x = r.x + cos * arm[0] - sin * arm[1] - arm[0], y = r.y + sin * arm[0] + cos * arm[1] - arm[1];
            boolean ready = !(trouble == Trouble.NO_POSITION && now);
            // Off, the real wheel coasts (about 80 ticks/s lost each second); the brake is much quicker.
            double braking = o == null ? 0 : brake.autoPower(t, o.launcher, wheel);
            if (o != null && o.launcher > 0) wheel += (STEP / .25) * (o.launcher * launcherFraction - wheel);
            else wheel = Math.max(0, wheel - (braking < 0 ? 500 : 80) * STEP);
            if (o != null && (o.feed || o.launcher > 0)) check(braking == 0, "Never brake while shooting, t=" + t);
            if (braking < 0) result.braked = true;
            o = a.tick(t, frame(i, secondary), ready ? x : Double.NaN, ready ? y : Double.NaN, ready ? r.h : Double.NaN, wheel, ready);
            if (!ready && !o.feed) check(o.forward == 0 && o.strafe == 0 && o.turn == 0, "Never drive without a position, t=" + t);
            boolean collecting = o.phase.startsWith("GARDEN") || o.phase.startsWith("FLOWER");
            check(o.drainerShoot == (o.launcher > 0 && !collecting) && !(o.drainerShoot && o.drainerDown), "Drainer partly down exactly while the launcher runs, t=" + t);
            if (o.feed) check(o.drainerShoot, "Never feed with the drainer in the way, t=" + t);
            if (o.phase.startsWith("GARDEN")) check(!o.drainerShoot && !o.drainerDown, "Garden needs the drainer up, t=" + t);
            if (o.feed && !fedBefore) result.feeds++;
            fedBefore = o.feed;
            if (!o.phase.equals(last)) { result.log += String.format(Locale.US, "%n  %.2f %s (%s)", t, o.phase, o.reason); last = o.phase; turnX = x; turnY = y; }
            if (o.phase.contains("TURN INTAKE") || o.phase.contains("TURN SHOOTER"))
                result.worstTurnOff = Math.max(result.worstTurnOff, Math.hypot(x - turnX, y - turnY));
            if (o.finished) { result.doneAt = t; break; }
            r.step(o.forward, o.strafe, o.turn, false, STEP);
            if (o.phase.startsWith("FLOWER") && r.x < 5.1) { r.x = 5.1; r.vf = 0; }
        }
        result.reason = o.reason; result.parked = o.reason.equals("Finished departure");
        double cos = Math.cos(r.h), sin = Math.sin(r.h);
        result.endOff = Math.hypot(r.x + cos * arm[0] - sin * arm[1] - arm[0] - slot.x, r.y + sin * arm[0] + cos * arm[1] - arm[1] - slot.y);
        return result;
    }
    private static IsHiveReadyForShot.Frame frame(int stamp, boolean secondary) {
        return new IsHiveReadyForShot.Frame(stamp, PollenHiveTest.tag(secondary ? 33 : 37, 52, 10, 60, PollenHiveTest.M));
    }

    /** The turn that ended both primaries. The first 60 degrees used to be enough to fail it. */
    private static void turnHoldsItsSpot() {
        double radians = Math.PI - Math.toRadians(17.5);
        check(2 * Math.hypot(FIELD_ARM[0], FIELD_ARM[1]) * Math.sin(radians / 2) > 1.5, "Uncorrected, the field robot slides well past 1 in");
        for (double scale : new double[]{0, 1, 2, 3}) for (boolean secondary : new boolean[]{false, true}) {
            Result r = run(secondary, new double[]{FIELD_ARM[0] * scale, FIELD_ARM[1] * scale}, Trouble.NONE, 0, 0, 1);
            String name = (secondary ? "secondary" : "primary") + " slide x" + scale;
            check(r.braked, name + ": the flywheel is braked after a volley");
            check(r.parked && r.endOff < 1 && r.feeds == 2, name + ": both volleys and park: " + r.feeds + " " + r.endOff + " " + r.reason + r.log);
            if (scale <= 1) check(r.worstTurnOff < PollenHiveMotion.TURN_DRIFT_IN, name + ": stays within the turn's room: " + r.worstTurnOff);
            System.out.printf(Locale.US, "  %s: worst %.2f in off during turns, parked %.2f s%n", name, r.worstTurnOff, r.doneAt);
        }
    }

    private static void alwaysParks() {
        int runs = 0;
        for (boolean secondary : new boolean[]{false, true}) for (Trouble trouble : Trouble.values()) {
            if (trouble == Trouble.NONE) continue;
            for (double seconds : trouble == Trouble.BUMP || trouble == Trouble.LOOP_GAP ? new double[]{1} : new double[]{.04, 1, 3})
                for (double from = .1; from < 22; from += .35) {
                    Result r = run(secondary, FIELD_ARM, trouble, from, seconds, 1);
                    runs++;
                    check(r.parked && r.endOff < 1, (secondary ? "secondary" : "primary") + " " + trouble + " for " + seconds
                            + " s at " + from + " must still park: " + r.reason + ", " + r.endOff + " in off" + r.log);
                }
        }
        System.out.println("  parked in all " + runs + " runs with trouble injected");
    }

    /** The weighted wheel held 95 % of its target on 2026-12-11; "ready" is 96 %. */
    private static void launcherJustUnderReady() {
        for (boolean secondary : new boolean[]{false, true}) {
            Result r = run(secondary, FIELD_ARM, Trouble.NONE, 0, 0, .947);
            check(r.parked && r.feeds == 2, "Launcher at 94.7 % still fires both volleys: " + r.feeds + r.log);
            Result dead = run(secondary, FIELD_ARM, Trouble.NONE, 0, 0, 0);
            check(dead.parked && dead.feeds == (secondary ? 0 : 1), "Dead launcher parks: " + dead.feeds + dead.log);
        }
    }

    private static void flywheelBrake() {
        PollenFlywheelBrake b = new PollenFlywheelBrake();
        check(b.power(0, 0, 900) == 0 && b.power(5, 0, 900) == 0, "Never shot: never brakes");
        double wheel = 1000, stoppedAt = Double.NaN, t = 10;
        check(b.power(t, 1060, wheel) == 0, "Shooting");
        for (; t < 20; t += STEP) { // R1 released at t = 10
            double p = b.power(t, 0, wheel);
            if (t < 11.49) check(p == 0, "Coasts for 1.5 s first");
            if (t > 11.53 && wheel > 60) check(p == -PollenFlywheelBrake.POWER && b.braking(), "Then brakes");
            wheel += p < 0 ? -500 * STEP : -80 * STEP;
            if (wheel < 0) wheel = 0;
            if (p == 0 && t > 11.6 && Double.isNaN(stoppedAt)) stoppedAt = t;
        }
        check(stoppedAt < 14 && !b.braking() && b.note().contains("stopped") && b.note() == null, "Stops once: " + stoppedAt);
        b.power(30, 1060, 1000); b.power(32, 0, 900);
        check(b.braking() && b.power(32.1, 1060, 800) == 0 && !b.braking() && b.power(32.2, 0, 800) == 0, "R1 cancels the brake and restarts the 1.5 s");
        check(b.power(33.7, 0, 800) < 0 && b.power(33.8, -140, 700) == 0 && b.power(40, 0, 500) == 0, "L1 takes over");
        b.power(50, 1060, 1000); b.power(52, 0, 900);
        check(b.power(55.9, 0, 900) < 0 && b.power(56.1, 0, 900) == 0 && b.power(60, 0, 900) == 0, "A stuck speed reading cannot brake for long");
        b.autoPower(27, 1060, 1000);
        check(b.autoPower(29, 0, 900) < 0 && b.autoPower(29.95, 0, 800) == 0, "Auto: never after the period ends");
        b.power(70, 1060, 1000);
        check(b.power(72, 0, Double.NaN) == 0, "No reading: no brake");
    }
    private static void drainer() {
        PollenServoWatch w = new PollenServoWatch();
        check(!w.command(0, .45) && w.wantsReading(0), "The first position is not a change");
        w.reading(0, 12);
        check(w.command(1, .02) && !w.command(1.02, .02) && w.result(1.5) == null, "X is one change; wait a second");
        w.reading(1.1, 640); w.reading(1.3, 90);
        String r = w.result(2.01);
        check(r != null && r.contains("12 before") && r.contains("640 peak") && w.result(2.1) == null, "One result per move: " + r);
        check(Math.abs(PollenTeleOpTuning.autoDrainer(true) - .364) < 1e-9 && PollenTeleOpTuning.autoDrainer(false) == .45, "20 % of the way from .45 to .02");
        check(PollenTeleOpTuning.drainerPosition(.02, true, .45, .02) == .02, "Already lower: stays there");
        check(Math.abs(PollenTeleOpTuning.drainerPosition(.2, true, .2, .7) - .3) < 1e-9, "Works if down is the bigger number");
    }
    private static void poseGuard() {
        PollenPoseGuard g = new PollenPoseGuard();
        check(!g.started() && g.update(null, false)[0] == 0 && !g.started(), "No zero before the first good reading");
        // The 2026-12-11 secondary: moved after INIT, so START is not at the INIT zero.
        double[] p = g.update(new double[]{4, -3, Math.PI / 2}, true);
        check(g.started() && g.ready() && Math.hypot(p[0], p[1]) < 1e-9 && Math.abs(p[2]) < 1e-9, "START is zero wherever the robot is");
        p = g.update(new double[]{4, 2, Math.PI / 2 + .1}, true);
        check(Math.abs(p[0] - 5) < 1e-9 && Math.abs(p[1]) < 1e-9 && Math.abs(p[2] - .1) < 1e-9, "Forward is the way it faced at START");
        check(!Double.isNaN(g.update(new double[]{Double.NaN, 0, 0}, true)[0]) && !g.ready(), "A bad reading keeps the last position, marked not ready");
        p = g.update(new double[]{4, 3, Math.PI / 2 + .1}, true);
        check(Math.abs(p[0] - 6) < 1e-9 && g.reanchors() == 0, "A short gap changes nothing");
        for (int i = 1; i <= 20; i++) p = g.update(new double[]{4, 3 + i, Math.PI / 2 + .1}, true);
        g.update(null, false);
        p = g.update(new double[]{0, 0, 0}, true);
        check(g.reanchors() == 1 && Math.abs(p[0] - 26) < 1e-9 && Math.abs(p[2] - .1) < 1e-9, "Restarted Pinpoint goes on from the last position");
        p = g.update(new double[]{1, 0, 0}, true);
        check(Math.abs(p[0] - 26 - Math.cos(.1)) < 1e-9 && Math.abs(p[1] - Math.sin(.1)) < 1e-9, "and keeps the right directions");
    }

    private static void agitatorUnstick() {
        PollenAgitatorUnstick u = new PollenAgitatorUnstick();
        for (int i = 0; i < 200; i++) check(u.power(i * STEP, 1, 0) == 1, "An encoder that never moved is not trusted");
        u = new PollenAgitatorUnstick();
        boolean reversed = false, forwardAgain = false; double rest = 0;
        for (int i = 0; i < 250; i++) {
            double t = i * STEP, power = u.power(t, 1, t < .5 ? 900 : 0);
            if (t < .5 + PollenAgitatorUnstick.STUCK_SECONDS - .03) check(power == 1, "No back-up before it is stuck");
            reversed |= power < 0; forwardAgain |= reversed && power == 1; if (power == 0) rest += STEP;
        }
        check(reversed && forwardAgain && u.count() >= PollenAgitatorUnstick.TRIES && rest > .9, "Backs up, tries again, then rests: " + u.count() + " " + rest);
        check(u.power(10, 0, 0) == 0 && u.power(10.02, 1, 1800) == 1, "Off stays off; a turning agitator is left alone");
    }

    private static void oldLauncherSpeed() {
        String old = "#Pollen hive primary-angled: changes from the code defaults, build pollen-hive-v48";
        Properties p = new Properties(); p.setProperty("launcher", "1140.0"); p.setProperty("startDelay", "2.0");
        check(PollenHiveSettings.dropOldLauncherSpeed(p, old).contains("1140") && !p.containsKey("launcher") && p.size() == 1, "Old flywheel speed dropped, other rows kept");
        p.setProperty("launcher", "1100.0");
        check(PollenHiveSettings.dropOldLauncherSpeed(p, old.replace("v48", "v62")).isEmpty() && p.containsKey("launcher"), "A speed saved now is kept");
        check(PollenHiveSettings.dropOldLauncherSpeed(p, null).isEmpty() && p.containsKey("launcher"), "Unknown build: kept");
    }

    private static void noAllianceStillRuns() {
        PollenHiveRoute c = new PollenHiveRoute(true, false, false, true);
        c.beginMatchSetup(); c.detectMatchAlliance(); c.validateForStart(true);
        check(c.side() == 0 && !c.needsMatchAlliance() && IsHiveReadyForShot.allowedCells(true, c.side()).length == 2, "The camera picks between both secondary cells");
        c.beginMatchSetup(); check(c.needsMatchAlliance(), "The next INIT asks again");
    }

    public static void main(String[] args) {
        flywheelBrake(); drainer(); poseGuard(); agitatorUnstick(); oldLauncherSpeed(); noAllianceStillRuns();
        turnHoldsItsSpot(); launcherJustUnderReady(); alwaysParks();
        System.out.println("PASS PollenHiveRecoveryTest: " + checks + " checks");
    }
}
