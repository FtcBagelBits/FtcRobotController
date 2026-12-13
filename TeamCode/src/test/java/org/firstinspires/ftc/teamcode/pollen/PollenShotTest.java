package org.firstinspires.ftc.teamcode.pollen;

/** Shot log (D-pad RIGHT/LEFT balls scored), controller light, launcher watch (spin-up and dips),
 * launcher PIDF with battery correction, agitator back-off. Simulated numbers, not robot data. */
public final class PollenShotTest {
    private static int checks;
    private static void check(boolean ok, String why) { checks++; if (!ok) throw new AssertionError(why); }
    private static void near(double actual, double expected, double tol, String why) {
        check(Math.abs(actual - expected) <= tol, why + ": expected " + expected + ", got " + actual);
    }

    public static void main(String[] args) {
        shotLog();
        light();
        watch();
        pidf();
        backOff();
        System.out.println("PollenShotTest passed " + checks + " checks");
    }

    private static void shotLog() {
        PollenShotLog log = new PollenShotLog();
        check(log.buttons(true, false) == null && log.shots() == 0, "taps before the first shot do nothing");
        log.buttons(false, false);
        String start = log.start("r1", 47.26, "camera", 1160, 12.3, -4.5, 181.2, 11.83);
        check(start.startsWith("SHOT n=1 how=r1 distance_in=47.3 source=camera target_tps=1160"), start);
        check(start.contains("x_in=12.3") && start.contains("heading_deg=181.2") && start.contains("battery_v=11.83"), start);
        check(log.scored() == -1, "a new shot is unmarked");
        String r = log.buttons(true, false);
        check(r != null && r.startsWith("SHOT_RESULT n=1 scored=1 how=r1 distance_in=47.3"), "first RIGHT = 1 scored: " + r);
        check(log.buttons(true, false) == null, "held RIGHT does not repeat");
        log.buttons(false, false);
        log.buttons(true, false); log.buttons(false, false);
        check(log.scored() == 2, "second RIGHT = 2");
        check(log.buttons(true, true) == null, "both arrows: nothing");
        log.buttons(false, false);
        log.buttons(false, true); log.buttons(false, false);
        check(log.scored() == 1, "LEFT = one fewer");
        String end = log.end(2.13, 4, 83.4);
        check("SHOT_END n=1 feed_s=2.13 dips=4 min_pct=83.4".equals(end), end);
        check(log.end(1, 1, 1) == null, "no second end for a closed shot");
        String after = log.buttons(true, false); log.buttons(false, false);
        check(after.contains("scored=2") && after.contains("dips=4"), "marking after the end still counts, with the dips: " + after);
        for (int i = 0; i < 10; i++) { log.buttons(true, false); log.buttons(false, false); }
        check(log.scored() == PollenShotLog.MAX_SCORED, "capped at MAX_SCORED");

        String s2 = log.start("circle", Double.NaN, "camera", 1220, Double.NaN, Double.NaN, Double.NaN, Double.NaN);
        check(s2.contains("n=2") && s2.contains("distance_in=NaN source=none") && s2.contains("x_in=NaN"),
                "unknown distance: source none, NaN pose: " + s2);
        String zero = log.buttons(false, true); log.buttons(false, false);
        check(zero.contains("n=2 scored=0") && zero.contains("dips=NaN"), "first LEFT = 0 scored (a miss), on the new shot: " + zero);
        log.buttons(false, true); log.buttons(false, false);
        check(log.scored() == 0, "never below 0");
        for (String row : new String[]{start, r, end, s2, zero})
            check(row.length() <= 200, "rows fit the run history's 200-character notes: " + row.length());
        check(log.screen().startsWith("shot 2 (circle"), log.screen());
    }

    private static void light() {
        IsHiveReadyForShot.State up = IsHiveReadyForShot.State.UP, down = IsHiveReadyForShot.State.DOWN,
                unknown = IsHiveReadyForShot.State.UNKNOWN;
        check(PollenShotLight.decide(45, up, Double.NaN, 38, 52).color == PollenShotLight.Color.GREEN, "camera, in range, UP: green");
        check(PollenShotLight.decide(45, unknown, Double.NaN, 38, 52).color == PollenShotLight.Color.GREEN, "unsure height does not block green");
        check(PollenShotLight.decide(38, up, 1, 38, 52).color == PollenShotLight.Color.GREEN, "range ends are inside");
        check(PollenShotLight.decide(52.01, up, 1, 38, 52).color == PollenShotLight.Color.YELLOW, "just past far: yellow");
        check(PollenShotLight.decide(30, up, 1, 38, 52).color == PollenShotLight.Color.YELLOW, "too close: yellow");
        check(PollenShotLight.decide(45, down, 45, 38, 52).color == PollenShotLight.Color.RED, "our cell DOWN: red");
        check(PollenShotLight.decide(Double.NaN, unknown, 45, 38, 52).color == PollenShotLight.Color.YELLOW, "odometry only: yellow");
        check(PollenShotLight.decide(Double.NaN, unknown, Double.NaN, 38, 52).color == PollenShotLight.Color.RED, "nothing known: red");

        PollenShotLight l = new PollenShotLight();
        PollenShotLight.Reading g = PollenShotLight.decide(45, up, 45, 38, 52), y = PollenShotLight.decide(Double.NaN, unknown, 45, 38, 52);
        check(l.update(0, g) == PollenShotLight.Color.GREEN, "first reading is sent at once");
        check(l.update(.02, g) == null, "same colour: nothing to send");
        check(l.update(.04, y) == null && l.update(.2, y) == null, "a new colour must hold");
        check(l.update(.22, g) == null && l.shown() == PollenShotLight.Color.GREEN, "a flicker back resets the hold");
        l.update(.3, y);
        check(l.update(.5, y) == null, "held only 0.2 s");
        check(l.update(.56, y) == PollenShotLight.Color.YELLOW, "held 0.26 s: changes");
        check(l.update(5.0, y) == null && l.update(5.57, y) == PollenShotLight.Color.YELLOW, "resent every 5 s");
        check(l.screen().startsWith("YELLOW (odometry only"), l.screen());

        // Per-frame UP/DOWN from the median tag height (lens 10.5 in, no tilt; tags straight ahead).
        IsHiveReadyForShot.Mount m = new IsHiveReadyForShot.Mount(10.5, 0, 0, 49.7, 35.6, 2.0, 12.5);
        double upY = -(49.7 - 10.5) * .0254, downY = -(35.6 - 10.5) * .0254;
        IsHiveReadyForShot.Frame f = new IsHiveReadyForShot.Frame(1,
                new IsHiveReadyForShot.Tag(30, 0, upY, 1), new IsHiveReadyForShot.Tag(31, .05, upY, 1),
                new IsHiveReadyForShot.Tag(38, 0, downY, 1));
        IsHiveReadyForShot.State s30 = PollenShotLight.cellState(f, m, 30), s38 = PollenShotLight.cellState(f, m, 38);
        check(s30 == up, "cell 30 tags at UP height: " + s30 + " " + m.heightIn(f.tags[0]));
        check(s38 == down, "cell 38 tag at DOWN height: " + s38);
        check(PollenShotLight.cellState(f, m, 42) == unknown && PollenShotLight.cellState(null, m, 30) == unknown
                && PollenShotLight.cellState(f, null, 30) == unknown, "no tags, no frame or no mount: UNKNOWN");
    }

    private static void watch() {
        PollenLauncherWatch w = new PollenLauncherWatch();
        double t = 0, dt = .02, target = 1160;
        check(w.tick(t, 0, 0, false) == null, "off: nothing");
        // Spin-up: 0 -> target over 0.8 s.
        double v = 0;
        for (; t < 1.0; t += dt) { v = Math.min(target, v + target * dt / .8); w.tick(t, target, v, false); }
        near(w.spinupSeconds(), .78, .05, "spin-up time to within 4%");
        // Four balls: each drops the wheel 120 then recovers over 0.2 s.
        double feedStart = t;
        String done = null;
        double[] ballAt = {.1, .5, .9, 1.4};
        for (; t < feedStart + 2.0; t += dt) {
            double s = t - feedStart, speed = target;
            for (double b : ballAt) if (s >= b && s < b + .2) speed = target - 120 * (1 - (s - b) / .2);
            check(w.tick(t, target, speed, true) == null, "no row while feeding");
        }
        check(w.dips() == 4 && w.feeding(), "four balls = four dips: " + w.dips());
        done = w.tick(t, target, target, false);
        check(done != null && done.startsWith("VOLLEY n=1 target_tps=1160 spinup_s=0.7") && done.contains("dips=4"), done);
        near(w.lastMinPct(), 100 * (1160 - 120) / 1160.0, .5, "lowest speed in percent");
        near(w.lastFeedSeconds(), 2.0, .03, "feed time");
        check(done.contains("unrecovered=false") && done.contains("last_dip_s=1.4"), done);
        // A double dip without a REARM_TPS rise counts once (the Codex rule).
        PollenLauncherWatch w2 = new PollenLauncherWatch();
        w2.tick(0, 1000, 1000, false);
        w2.tick(.02, 1000, 1000, true);
        w2.tick(.04, 1000, 930, true); w2.tick(.06, 1000, 950, true); w2.tick(.08, 1000, 900, true);
        check(w2.dips() == 1, "a partial recovery under REARM_TPS is the same dip");
        w2.tick(.10, 1000, 960, true); w2.tick(.12, 1000, 880, true);
        check(w2.dips() == 2, "a rise of REARM_TPS rearms");
        String end = w2.tick(.14, 0, 700, true);
        check(end != null && end.contains("unrecovered=true"), "stopping mid-dip ends the volley, unrecovered: " + end);
        check(w2.tick(.2, 0, 0, false) == null, "only one row per volley");
        // Bad encoder (NaN): no crash, no dips.
        PollenLauncherWatch w3 = new PollenLauncherWatch();
        w3.tick(0, 1160, Double.NaN, true);
        String nanEnd = w3.tick(1, 0, Double.NaN, false);
        check(nanEnd.contains("dips=0") && nanEnd.contains("min_pct=NaN") && nanEnd.contains("spinup_s=NaN"), nanEnd);
    }

    private static void pidf() {
        near(PollenLauncherPidf.compensatedF(12.5, 12.5), 12.5, 1e-9, "nominal battery: F unchanged");
        near(PollenLauncherPidf.compensatedF(12.5, 10), 15.625, 1e-9, "10 V: F x 1.25");
        near(PollenLauncherPidf.compensatedF(12.5, 13.5), 12.5 * 12.5 / 13.5, 1e-9, "fresh battery: a little less");
        near(PollenLauncherPidf.compensatedF(12.5, 9.5), 12.5 * 12.5 / 9.5, 1e-9, "9.5 V: inside the cap");
        near(PollenLauncherPidf.compensatedF(12.5, 9.1), 12.5 * PollenLauncherPidf.MAX_SCALE, 1e-9, "9.1 V: capped at MAX_SCALE");
        near(PollenLauncherPidf.compensatedF(12.5, 8), 12.5, 1e-9, "below MIN_VOLTS: not believed");
        near(PollenLauncherPidf.compensatedF(12.5, Double.NaN), 12.5, 0, "no reading: F unchanged");
        near(PollenLauncherPidf.compensatedF(12.5, 15), 12.5, 0, "above MAX_VOLTS: not believed");

        PollenLauncherPidf off = new PollenLauncherPidf(40, 12.5, false);
        near(off.send(0, 10), 12.5, 0, "first send always, plain F when off");
        check(Double.isNaN(off.send(5, 9.5)), "off: never resent");
        PollenLauncherPidf on = new PollenLauncherPidf(40, 12.5, true);
        near(on.send(0, Double.NaN), 12.5, 0, "on, no battery yet: plain F");
        check(Double.isNaN(on.send(.5, 10)), "not within MIN_RESEND_SECONDS");
        near(on.send(1.1, 10), 15.625, 1e-9, "battery sag: resent");
        check(Double.isNaN(on.send(3, 9.95)), "a 0.5% change is not worth a message");
        near(on.sentF(), 15.625, 1e-9, "sentF remembers");
        check(on.describe().contains("pidf_p=40.0") && on.describe().contains("f_battery_comp=on"), on.describe());
    }

    private static void backOff() {
        PollenAgitatorBackOff off = new PollenAgitatorBackOff(0);
        off.start(0);
        check(!off.enabled() && !off.active(0) && off.agitator(0, .7) == .7, "0 s = off, agitator untouched");
        PollenAgitatorBackOff b = new PollenAgitatorBackOff(.2);
        b.start(1);
        check(b.active(1.1) && b.agitator(1.1, 1) == PollenAgitatorBackOff.POWER, "backs off after a spin-up");
        check(!b.active(1.21) && b.agitator(1.21, 1) == 1, "then the normal command");
        b.start(2); b.cancel();
        check(!b.active(2.05), "cancel stops it at once");
        near(new PollenAgitatorBackOff(5).seconds(), PollenAgitatorBackOff.MAX_SECONDS, 0, "capped");
    }
}
