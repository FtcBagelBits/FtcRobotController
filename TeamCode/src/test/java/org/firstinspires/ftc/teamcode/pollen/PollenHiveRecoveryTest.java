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

    private enum Trouble { NONE, BLOCKED, NO_POSITION, LOOP_GAP, BUMP, NO_TURN, WEDGED, WEAK, SPOT_TAKEN, PARK_INTAKE_OFF }
    private static final class Result {
        boolean parked, braked, parkAgitator; double endOff, worstTurnOff; int feeds; String log = "", reason = ""; double doneAt = Double.NaN;
    }

    private static final String[] MODES = {"primary-angled", "secondary-angled", "primary-garden-angled", "primary-side-flower"};
    private static Result run(boolean secondary, double[] arm, Trouble trouble, double from, double seconds, double launcherFraction) {
        return run(secondary ? "secondary-angled" : "primary-angled", arm, trouble, from, seconds, launcherFraction);
    }
    private static Result run(String mode, double[] arm, Trouble trouble, double from, double seconds, double launcherFraction) {
        PollenHiveRoute c = PollenRoutePlan.route(mode);
        // WEDGED: `from` is the angle the turn stops at and `seconds` a longer first feed, so it happens later.
        if (trouble == Trouble.WEDGED) c.v[c.values.index("matchFirstFeed")] += seconds;
        boolean secondary = c.secondary, parkIntake = !secondary && trouble != Trouble.PARK_INTAKE_OFF;
        if (trouble == Trouble.PARK_INTAKE_OFF) c.values.edit(c.values.index("parkIntake"), -1); // one D-pad press
        PollenHiveAuto a = new PollenHiveAuto(c, new IsHiveReadyForShot(PollenHiveTest.M, IsHiveReadyForShot.allowedCells(secondary, 1)[0]));
        a.start(0);
        PollenOdometryTest.SimRobot r = new PollenOdometryTest.SimRobot();
        if (!secondary) r.leftLimit = PollenFieldGeometry.END_WALL_INCHES - 9 + PollenFieldGeometry.PRIMARY_START_X_INCHES;
        PollenHiveRoute.Node[] park = c.collectionPark();
        PollenHiveRoute.Node slot = park[park.length - 1];
        Result result = new Result();
        PollenHiveAuto.Output o = null;
        PollenFlywheelBrake brake = new PollenFlywheelBrake();
        boolean wedgeFree = false, bumped = false, fedBefore = false, gapDone = false;
        double wheel = 0, turnX = 0, turnY = 0, wedgeX = Double.NaN, wedgeY = Double.NaN;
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
            boolean toFlower = c.flower && o.phase.startsWith("OUTBOUND"); // v72: up until the lineup spot
            check(o.drainerShoot == (o.launcher > 0 && !collecting && !toFlower) && !(o.drainerShoot && o.drainerDown), "Drainer partly down exactly while the launcher runs, t=" + t);
            if (o.feed) check(o.drainerShoot, "Never feed with the drainer in the way, t=" + t);
            if (o.phase.startsWith("GARDEN")) check(!o.drainerShoot && !o.drainerDown, "Garden needs the drainer up, t=" + t);
            if (o.phase.startsWith("PARK:")) { // v83: primaries only
                check(o.intake == (parkIntake ? -1 : 0), mode + ": intake backwards on the primary's park drive, t=" + t);
                check(o.agitator == (!parkIntake || wheel >= 300 ? 0 : .25), mode + ": agitator .25 once the flywheel is slow, t=" + t);
                result.parkAgitator |= o.agitator > 0;
            } else check(o.intake >= 0, mode + ": never backwards before parking, t=" + t);
            if (o.finished) check(o.intake == 0 && o.agitator == 0, "All stopped once parked");
            if (o.feed && !fedBefore) result.feeds++;
            fedBefore = o.feed;
            if (!o.phase.equals(last)) { result.log += String.format(Locale.US, "%n  %.2f %s (%s)", t, o.phase, o.reason); last = o.phase; turnX = x; turnY = y; }
            if (o.phase.contains("TURN INTAKE") || o.phase.contains("TURN SHOOTER"))
                result.worstTurnOff = Math.max(result.worstTurnOff, Math.hypot(x - turnX, y - turnY));
            if (o.finished) { result.doneAt = t; break; }
            // WEAK: a drive command below `from` does not move the robot (2026-12-12, back right wheel slipping).
            boolean tooWeak = trouble == Trouble.WEAK && Math.hypot(o.forward, o.strafe) < from;
            double oldX = r.x, oldY = r.y;
            r.step(tooWeak ? 0 : o.forward, tooWeak ? 0 : o.strafe, o.turn, false, STEP);
            // SPOT_TAKEN: from `seconds` on, another robot holds us `from` inches off the shot spot.
            double toSpot = Math.hypot(r.x - c.shotX(), r.y - c.shotY());
            if (trouble == Trouble.SPOT_TAKEN && t >= seconds && toSpot < from && toSpot < Math.hypot(oldX - c.shotX(), oldY - c.shotY())) {
                r.x = oldX; r.y = oldY; r.vf = r.vl = 0;
            }
            PollenRoutePlan.flowerStops(c, o, r);
            if (trouble == Trouble.WEDGED) {
                // A ball beside the robot: near the turn spot it cannot turn past `from` degrees, and the
                // squeeze pushes it 1.8 in back and left, as traced in match 1797097274199.
                if (Double.isNaN(wedgeX) && o.phase.contains("TURN SHOOTER")) { wedgeX = r.x; wedgeY = r.y; }
                double squeeze = Math.toRadians(from) + .15 - r.h;
                wedgeFree |= Math.hypot(r.x - wedgeX, r.y - wedgeY) >= 4; // driven clear: the loose ball no longer holds it
                if (!wedgeFree && !Double.isNaN(wedgeX) && squeeze > 0) {
                    r.h = Math.max(r.h, Math.toRadians(from));
                    r.x = Math.min(r.x, wedgeX - 1.4 * Math.min(1, squeeze / .15));
                    r.y = Math.max(r.y, wedgeY + 1.2 * Math.min(1, squeeze / .15));
                }
            }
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
            check(r.parkAgitator != secondary, name + ": agitator runs on the way to park, primary only");
            check(r.parked && r.endOff < 1 && r.feeds == 2, name + ": both volleys and park: " + r.feeds + " " + r.endOff + " " + r.reason + r.log);
            if (scale <= 1) check(r.worstTurnOff < PollenHiveMotion.TURN_DRIFT_IN, name + ": stays within the turn's room: " + r.worstTurnOff);
            System.out.printf(Locale.US, "  %s: worst %.2f in off during turns, parked %.2f s%n", name, r.worstTurnOff, r.doneAt);
        }
    }

    private static void alwaysParks() {
        int runs = 0;
        for (String mode : MODES) for (Trouble trouble : Trouble.values()) {
            if (trouble == Trouble.NONE || trouble.ordinal() >= Trouble.WEDGED.ordinal()) continue; // their own tests
            for (double seconds : trouble == Trouble.BUMP || trouble == Trouble.LOOP_GAP ? new double[]{1} : new double[]{.04, 1, 3})
                for (double from = .1; from < 22; from += .35) {
                    Result r = run(mode, FIELD_ARM, trouble, from, seconds, 1);
                    runs++;
                    check(r.parked && r.endOff < 1, mode + " " + trouble + " for " + seconds
                            + " s at " + from + " must still park: " + r.reason + ", " + r.endOff + " in off" + r.log);
                }
        }
        System.out.println("  parked in all " + runs + " runs with trouble injected");
    }

    /** 2026-12-12, match 1797097274199: a ball stopped the turn away from the flower 6-8 degrees short.
     * The robot pushed, recentered and pushed again for 9.8 s and never parked. */
    private static void ballStopsTheTurnHome() {
        // 4.4 s later puts the turn at 20.4 s, as in the match.
        for (double late : new double[]{0, 4.4}) for (double degrees : new double[]{4, 7, 15, 25, 40, 60, 80}) {
            Result r = run("primary-side-flower", FIELD_ARM, Trouble.WEDGED, degrees, late, 1);
            check(r.parked && r.endOff < 1, "Ball stops the turn home " + degrees + " degrees short: still park: "
                    + r.reason + ", " + r.endOff + " in off" + r.log);
            System.out.printf(Locale.US, "  turn stopped %.0f deg short, %.1f s late: parked at %.2f s, %d volleys%n", degrees, late, r.doneAt, r.feeds);
        }
    }

    /** 2026-12-12: three autos stopped .55-.65 in short of the shot spot or a park waypoint, pushed too
     * gently to move, and waited out 12 s limits. Missing the shot spot must never cost the park. */
    private static void missedSpotStillParks() {
        StringBuilder failed = new StringBuilder();
        for (String mode : MODES) {
            for (double power : new double[]{.12, .15, .17, .2}) {
                Result r = run(mode, FIELD_ARM, Trouble.WEAK, power, 0, 1);
                System.out.printf(Locale.US, "  %s, drive power under %.2f does nothing: %s %.2f s, %.1f in off, %d volleys%n", mode, power, r.reason, r.doneAt, r.endOff, r.feeds);
                if (!r.parked || r.endOff > 2 || r.feeds < 1) failed.append(mode + " weak " + power + " " + r.reason + " " + r.endOff + r.log + "\n");
            }
            for (double late : new double[]{0, 9}) for (double off : new double[]{1.2, 2.5, 5, 8}) {
                Result r = run(mode, FIELD_ARM, Trouble.SPOT_TAKEN, off, late, 1);
                System.out.printf(Locale.US, "  %s, held %.1f in off the spot from %.0f s: %s %.2f s, %.1f in off, %d volleys%n", mode, off, late, r.reason, r.doneAt, r.endOff, r.feeds);
                // Known limit: a primary blocked 5 in or more short at the start is boxed in by the end wall.
                if (!mode.startsWith("secondary") && late == 0 && off >= 5) continue;
                if (!r.parked || r.endOff > 2) failed.append(mode + " held " + off + " from " + late + " " + r.reason + " " + r.endOff + r.log + "\n");
            }
        }
        check(failed.length() == 0, "Missed the spot: still park: " + failed);
    }

    /** v84: the primary's park intake is an INIT row, default ON; OFF drives and parks exactly the same. */
    private static void parkIntakeRow() {
        for (String mode : PollenRoutePlan.MODES) {
            PollenHiveRoute c = PollenRoutePlan.route(mode);
            boolean shown = false;
            for (int i : c.menuOrder(PollenHiveAuto.Run.MATCH)) shown |= c.values.rows[i].key.equals("parkIntake");
            check(shown == !c.secondary && c.parkIntake() == !c.secondary, mode + ": park intake row on primaries only, default ON");
            if (c.secondary) continue;
            int row = c.values.index("parkIntake");
            check(c.values.line(row).equals("Reverse intake while parking: ON"), c.values.line(row));
            c.values.edit(row, -1);
            check(!c.parkIntake() && c.values.text(row).equals("OFF") && c.values.unsaved(row), "Turned off in INIT");
            PollenHiveRoute saved = PollenRoutePlan.route(mode);
            check(saved.values.load(c.values.overrides()).isEmpty() && !saved.parkIntake(), "Square keeps it off");
            if (!java.util.Arrays.asList(MODES).contains(mode)) continue;
            Result on = run(mode, FIELD_ARM, Trouble.NONE, 0, 0, 1), off = run(mode, FIELD_ARM, Trouble.PARK_INTAKE_OFF, 0, 0, 1);
            check(on.parkAgitator && !off.parkAgitator && off.parked && on.log.equals(off.log), mode + ": same auto with the row off");
        }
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

    private static void jamClear() {
        PollenJamClear j = new PollenJamClear();
        for (int i = 0; i < 200; i++) { j.update(i * STEP, 1, 0, 1, 0); check(j.agitator == 1 && j.intake == 1, "An encoder that never moved is not trusted"); }
        // 2026-12-11: both lock up while shooting, and rattle for a moment after each back-up.
        j = new PollenJamClear();
        boolean together = false, again = false; double rest = 0;
        for (int i = 0; i < 250; i++) {
            double t = i * STEP, rattle = i % 40 == 0 ? 400 : 0;
            j.update(t, 1, t < .6 ? 1800 : rattle, 1, t < .6 ? 2500 : rattle);
            if (t < .6 + PollenJamClear.STUCK_SECONDS - .03) check(j.agitator == 1 && j.intake == 1, "No back-up before it is stuck");
            together |= j.agitator < 0 && j.intake < 0; again |= together && j.agitator == 1; if (j.agitator == 0) rest += STEP;
        }
        check(together && again && j.count() >= PollenJamClear.TRIES && rest > .9, "Both back up, try again, then rest: " + j.count() + " " + rest);
        // The intake locks at the flower: both back up. A gentle agitator stalled by a full robot is left alone.
        j = new PollenJamClear(); together = false;
        for (int i = 0; i < 100; i++) { j.update(i * STEP, .25, 0, 1, 2500); check(j.agitator == .25 && j.intake == 1, "A full robot is not a jam"); }
        for (int i = 100; i < 150; i++) { j.update(i * STEP, .25, 0, 1, 0); together |= j.agitator < 0 && j.intake < 0; }
        check(together && j.note().startsWith("intake stuck"), "A locked intake backs up, with the agitator");
        // A jammed intake never interrupts an agitator that is feeding.
        j = new PollenJamClear(); together = false;
        for (int i = 0; i < 200; i++) { double t = i * STEP; j.update(t, 1, 1800, 1, t < .6 ? 2500 : 0); check(j.agitator == 1, "Keeps feeding"); together |= j.intake < 0; }
        check(together, "Only the intake backs up");
        j.update(10, 0, 0, 0, 0); check(j.agitator == 0 && j.intake == 0, "Off stays off");
    }

    private static void oldLauncherSpeed() {
        String old = "#Pollen hive primary-angled: changes from the code defaults, build pollen-hive-v48";
        Properties p = new Properties(); p.setProperty("launcher", "1140.0"); p.setProperty("startDelay", "2.0");
        check(PollenHiveSettings.dropOldLauncherSpeed(p, old).contains("1140") && !p.containsKey("launcher") && p.size() == 1, "Old flywheel speed dropped, other rows kept");
        p.setProperty("launcher", "1100.0");
        check(PollenHiveSettings.dropOldLauncherSpeed(p, old.replace("v48", "v70")).isEmpty() && p.containsKey("launcher"), "A speed saved now is kept");
        Properties q = new Properties(); q.setProperty("launcher", "1100.0");
        check(!PollenHiveSettings.dropOldLauncherSpeed(q, old.replace("v48", "v69")).isEmpty() && q.isEmpty(), "A speed for the old gains is dropped");
        for (boolean secondary : new boolean[]{false, true}) {
            PollenHiveRoute c = new PollenHiveRoute(secondary, false, false, true);
            check(c.launcherP() == PollenLauncherPidf.P && c.launcherF() == PollenLauncherPidf.F, "Autos start from the shared gains");
            c.values.edit(c.values.index("launcherP"), -1); check(c.launcherP() == PollenLauncherPidf.P - 5, "INIT changes P");
        }
        check(PollenHiveSettings.dropOldLauncherSpeed(p, null).isEmpty() && p.containsKey("launcher"), "Unknown build: kept");
    }

    /** The v73 robot read no frames during the drive or settle. Even a cell already UP waits. */
    private static void secondaryCamera() {
        for (int hz : new int[]{9, 10}) {
            PollenHiveRoute c = PollenRoutePlan.route("secondary-angled");
            PollenHiveAuto a = new PollenHiveAuto(c, new IsHiveReadyForShot(PollenHiveTest.M, 30));
            a.start(0);
            PollenOdometryTest.SimRobot r = new PollenOdometryTest.SimRobot();
            PollenHiveAuto.Output o = null;
            double firstCheck = Double.NaN, firstFeed = Double.NaN;
            boolean second = false;
            for (int i = 1; i <= 1501; i++) {
                double t = i * STEP;
                boolean checkNow = a.checksHive();
                check(checkNow == (o != null && o.phase.equals("FIRST")), "Camera only in FIRST");
                if (checkNow && Double.isNaN(firstCheck)) firstCheck = t;
                o = a.tick(t, checkNow ? frame((int) (t * hz), true) : null,
                        r.x, r.y, r.h, o == null ? 0 : o.launcher, true);
                if (o.feed && o.phase.equals("FIRST") && Double.isNaN(firstFeed)) firstFeed = t;
                if (o.feed && o.phase.equals("SECOND")) second = true;
                r.step(o.forward, o.strafe, o.turn, false, STEP);
                PollenRoutePlan.flowerStops(c, o, r);
                if (o.finished) break;
            }
            check(firstFeed - firstCheck >= 1 + 2.0 / hz && second, "Fresh confirmation, then ungated return");
            PollenRoutePlan.Run dropping = PollenRoutePlan.simulate(c, 0, 2.50, null, hz, 5.1);
            check(Double.isNaN(dropping.first) && dropping.parked, "No feed on a dropping cell");
        }
    }

    /** v74 betas: same shots and same park as the angled primary; only the pickup differs. */
    private static void newPickups() {
        for (String mode : new String[]{"primary-angled", "primary-garden-angled", "primary-side-flower"}) {
            Result r = run(mode, FIELD_ARM, Trouble.NONE, 0, 0, 1);
            check(r.parked && r.endOff < 1 && r.feeds == 2, mode + ": two volleys and park: " + r.feeds + " " + r.reason + r.log);
            System.out.printf(Locale.US, "  %s parked %.2f s%n", mode, r.doneAt);
        }
        PollenHiveRoute base = PollenRoutePlan.route("primary-angled");
        for (PollenHiveRoute c : new PollenHiveRoute[]{PollenRoutePlan.route("primary-garden-angled"), PollenRoutePlan.route("primary-side-flower")}) {
            for (int i = 0; i < base.v.length; i++) {
                String key = base.values.rows[i].key;
                if (key.startsWith("collection")) continue;
                if (key.equals("park3Left") && c.pickup == PollenHiveRoute.Pickup.SIDE_FLOWER) continue; // v78, competitionDefaults()
                check(c.values.get(key) == base.values.get(key), c.pickup + " keeps " + key);
            }
            check(c.shotHeading() == base.shotHeading(), c.pickup + " keeps the shot");
            double[] park = xy(c.collectionPark()), basePark = xy(base.collectionPark());
            int last = park.length - 1; // the parking spot's left value
            if (c.pickup == PollenHiveRoute.Pickup.SIDE_FLOWER) {
                check(Math.abs(park[last] - basePark[last] - 3) < 1e-9, "Side flower parks 3 in closer to the side wall");
                park[last] = basePark[last];
            }
            check(java.util.Arrays.equals(park, basePark), c.pickup + " keeps the rest of the park route");
            Properties saved = new Properties();
            saved.setProperty("launcherF", "15.0"); saved.setProperty("collectionEntryForward", "40"); saved.setProperty("matchGardenPasses", "3");
            PollenHiveSettings.dropCollection(saved);
            check(c.values.load(saved).isEmpty() && c.values.get("launcherF") == 15 && saved.size() == 1, "Saved primary settings carry over, its pickup rows do not");
        }
        PollenHiveRoute side = PollenRoutePlan.route("primary-side-flower");
        PollenHiveRoute.Node[] out = side.collectionOutbound();
        PollenHiveRoute.Node at = out[out.length - 1];
        double fieldX = side.startXInches() - at.y, fieldZ = PollenFieldGeometry.END_WALL_INCHES - 9 - at.x;
        check(Math.abs(fieldZ - 23.44) < .01 && Math.abs(fieldX + 70.585 - 9 - 41.58 / 2.54) < .01, "Lines up with the side-wall flower: " + fieldX + ", " + fieldZ);
        check(Math.abs(at.h - Math.PI / 2) < 1e-9, "Intake faces the side wall");
    }
    private static double[] xy(PollenHiveRoute.Node[] nodes) {
        double[] a = new double[2 * nodes.length];
        for (int i = 0; i < nodes.length; i++) { a[2 * i] = nodes[i].x; a[2 * i + 1] = nodes[i].y; }
        return a;
    }

    /** Replay the Dec 11 primary-angled overrides as inherited on the first beta INIT. */
    private static void betaTiming() {
        PollenHiveRoute base = PollenRoutePlan.route("primary-angled");
        for (String mode : new String[]{"primary-garden-angled", "primary-side-flower"}) {
            PollenHiveRoute c = PollenRoutePlan.route(mode);
            Properties saved = new Properties();
            saved.setProperty("aimTargetLeftIn", "2.0");
            saved.setProperty("launcherF", "15.0");
            saved.setProperty("matchFirstFeed", "3.5");
            PollenHiveSettings.dropCollection(saved);
            check(c.values.load(saved).isEmpty(), "Dec 11 settings load");
            c.selectMatchAlliance(true);
            c.validateForStart(true);
            if (!c.flower) check(c.pickupTripSeconds() > base.pickupTripSeconds()
                    && c.collectionEstimate() > base.collectionEstimate(), "Allow time for the angle and straightening");
            for (int hz : new int[]{9, 10}) {
                StringBuilder log = new StringBuilder();
                PollenRoutePlan.Run run = PollenRoutePlan.simulate(c, 0, Double.POSITIVE_INFINITY, log, hz, 5.1);
                double available = Math.min(c.feedDuration(true, true), run.parkStart - run.second);
                check(run.parked && run.secondFeed > 2.5 && Math.abs(run.secondFeed - available) < STEP + .001,
                        "Use the available return feed time and still park: " + run.secondFeed + log);
                check(log.indexOf("Collection complete") >= 0, "Expected a complete collection" + log);
                System.out.printf(Locale.US, "  %s Dec 11 rows, %d Hz: second feed %.2f s, parked %.2f s%n",
                        mode, hz, run.secondFeed, run.done);
            }
        }
    }

    private static void sideFlowerContact() {
        PollenHiveRoute side = PollenRoutePlan.route("primary-side-flower");
        PollenHiveSettings.Values tuning = side.collectionSettings();
        PollenHiveSettings.Values tested = PollenRoutePlan.route("secondary-angled").collectionSettings();
        for (PollenHiveSettings.Row row : tested.rows)
            check(tuning.get(row.key) == tested.get(row.key), "Keep secondary flower setting " + row.key);
        // Distance from the chassis to the wall. 9.5 in was observed on the secondary.
        for (double gap : new double[]{16, 9.5, 5.1, 0}) {
            StringBuilder log = new StringBuilder();
            PollenRoutePlan.Run r = PollenRoutePlan.simulate(side, 0, Double.POSITIVE_INFINITY, log, 10, gap);
            String path = log.toString();
            check(r.parked && path.contains("CLEAR COLLECTION SITE"), "Withdraw and park" + path);
            if (gap == 16 || gap == 0) {
                check(path.contains("Side flower out of range") && !path.contains("FLOWER: Left")
                        && !path.contains("Ingest forward"), "No shake on early block or missed stop" + path);
            } else {
                check(path.contains("insertion_cm=") && path.contains("FLOWER: Right 2")
                        && path.contains("FLOWER: Back out 2"), "Both shakes and cleanup cycles" + path);
            }
        }
    }

    private static void gardenRecovery() {
        for (String block : new String[]{"Turn for garden", "Inward pass", "Straighten at wall", "permanent", "late"}) {
            PollenHiveRoute c = PollenRoutePlan.route("primary-garden-angled");
            PollenOdometryTest.SimRobot r = new PollenOdometryTest.SimRobot();
            r.x = 13.4; r.y = 45; r.h = Math.PI;
            PollenCollectionSequence g = new PollenCollectionSequence(c.collectionKind(), c.collectionSettings(), r.x, r.y, r.h);
            PollenCollectionSequence.Output o = null;
            int retries = 0;
            for (int i = 1; i <= 750; i++) {
                o = g.tick(i * STEP, r.x, r.y, r.h, true, block.equals("late") ? 1 : 10);
                if (o.done || o.fault != null) break;
                if (o.note != null) retries++;
                r.stuck = (retries == 0 && o.phase.contains(block))
                        || ((block.equals("permanent") || block.equals("late")) && o.phase.contains("Inward pass"));
                r.step(o.forward, o.strafe, o.turn, false, STEP);
                PollenRoutePlan.gardenWalls(c, r);
            }
            check(retries == (block.equals("late") ? 0 : 1), "Retry once only with time: " + block + " " + retries);
            if (block.equals("permanent") || block.equals("late"))
                check(!o.done && o.fault != null && o.intake == 0, "Never call a blocked pass complete");
            else check(o.done && r.x < 1, "Successful square retry after " + block + " " + o.fault);
        }
    }

    /** The turned 18 in square against real walls (the simulated robot alone has no corners). */
    private static void angledGardenGeometry() {
        for (double angle : new double[]{11, 15, 20}) {
            PollenHiveRoute c = PollenRoutePlan.route("primary-garden-angled");
            c.v[c.values.index("collection.angleDeg")] = angle;
            PollenHiveAuto a = new PollenHiveAuto(c, new IsHiveReadyForShot(PollenHiveTest.M, IsHiveReadyForShot.allowedCells(false, 1)[0]));
            a.start(0);
            PollenOdometryTest.SimRobot r = new PollenOdometryTest.SimRobot();
            PollenHiveAuto.Output o = null; String last = "", log = ""; double in = Double.NaN, back = Double.NaN, pressed = 0;
            for (int i = 1; i <= 1501; i++) {
                double t = i * STEP;
                o = a.tick(t, a.checksHive() ? frame(i, false) : null, r.x, r.y, r.h, o == null ? 0 : o.launcher, true);
                if (!o.phase.equals(last)) {
                    log += String.format(Locale.US, "%n  %.2f %s x=%.2f y=%.2f h=%.1f", t, o.phase, r.x, r.y, Math.toDegrees(r.h));
                    if (o.phase.startsWith("GARDEN:") && Double.isNaN(in)) in = t;
                    if (o.phase.equals("GARDEN: GARDEN_STRAIGHTEN")) {
                        // Balls on the end wall, red garden (docs/POLLEN_FIELD_LAYOUT.md), from the turned front edge.
                        double turned = -PollenOdometryDrive.wrap(r.h - Math.PI);
                        check(Math.abs(Math.toDegrees(turned) - angle) < 3, "Goes in turned toward the side wall: " + Math.toDegrees(turned) + log);
                        double[] gap = new double[4]; double[] balls = {-69.31, -66.42, -63.53, -60.64};
                        for (int k = 0; k < 4; k++) {
                            double toWall = c.startXInches() - r.y - balls[k];        // ball, toward the side wall from the robot center
                            double front = (9 - Math.sin(turned) * toWall) / Math.cos(turned); // how far ahead of the center the front edge is there
                            gap[k] = r.x + 9 - front;                                  // from that edge to the end wall
                        }
                        if (angle == 11) check(gap[0] > 2.9 && gap[1] < 2.9 && gap[2] < 2.8 && gap[3] < 2.8,
                                "Reaches the three inner balls before the one at the side wall: " + java.util.Arrays.toString(gap));
                    }
                    if (o.phase.startsWith("RETURN") && Double.isNaN(back)) back = t;
                    last = o.phase;
                }
                r.step(o.forward, o.strafe, o.turn, false, STEP);
                double press = PollenRoutePlan.gardenWalls(c, r);
                if (o.phase.contains("Inward pass")) pressed = Math.max(pressed, press);
                if (o.finished) break;
            }
            check(pressed < .05, "The turned corner stays off the side wall: " + pressed + log);
            check(o.reason.equals("Finished departure"), "Parks: " + o.reason + log);
            check(!log.contains("GARDEN_RETRY"), "Clear garden needs no retry" + log);
            check(log.contains("Straighten at wall"), "Straightens at the wall" + log);
            System.out.printf(Locale.US, "  angled garden %.0f deg: pickup takes %.2f s%n", angle, back - in);
            if (angle == 11) System.out.println(log.substring(log.indexOf("GARDEN:") - 8, log.indexOf("RETURN")));
        }
    }

    private static void noAllianceStillRuns() {
        PollenHiveRoute c = new PollenHiveRoute(true, false, false, true);
        c.beginMatchSetup(); c.detectMatchAlliance(); c.validateForStart(true);
        check(c.side() == 0 && !c.needsMatchAlliance() && IsHiveReadyForShot.allowedCells(true, c.side()).length == 2, "The camera picks between both secondary cells");
        c.beginMatchSetup(); check(c.needsMatchAlliance(), "The next INIT asks again");
    }

    /** v78 (2026-12-12): every primary shoots at one speed (1020 since v80); only the side flower parks 3 in closer to the side wall. */
    private static void competitionDefaults() {
        for (String mode : PollenRoutePlan.MODES) {
            PollenHiveRoute c = PollenRoutePlan.route(mode);
            check(c.values.get("launcher") == (c.secondary ? 1060 : 1020), mode + " launcher speed");
            if (!c.secondary) {
                double closer = c.values.get("park3Left") - PollenRoutePlan.route("primary-angled").values.get("park3Left");
                check(Math.abs(closer - (mode.equals("primary-side-flower") ? 7.62 : 0)) < 1e-9, mode + " park distance from the side wall");
            }
        }
        check(new PollenShootTuning(null).value(PollenShootTuning.Field.FLYWHEEL) == 1020
                && new PollenShootTuning(null, false, true, true).value(PollenShootTuning.Field.FLYWHEEL) == 1020
                && new PollenShootTuning(null, true).value(PollenShootTuning.Field.FLYWHEEL) == 1060, "Odo and Timed autos: primary 1020, supporting 1060");
    }

    public static void main(String[] args) {
        flywheelBrake(); drainer(); poseGuard(); jamClear(); secondaryCamera(); newPickups(); betaTiming(); competitionDefaults(); sideFlowerContact(); gardenRecovery(); angledGardenGeometry(); oldLauncherSpeed(); noAllianceStillRuns();
        turnHoldsItsSpot(); ballStopsTheTurnHome(); missedSpotStillParks(); parkIntakeRow(); launcherJustUnderReady(); alwaysParks();
        System.out.println("PASS PollenHiveRecoveryTest: " + checks + " checks");
    }
}
