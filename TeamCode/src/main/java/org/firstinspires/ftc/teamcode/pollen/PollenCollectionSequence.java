package org.firstinspires.ftc.teamcode.pollen;

import java.util.ArrayList;
import java.util.List;

/** Collection from an established entry pose. Inputs are the same route inches/radians
 * as PollenHiveAuto. Call once per loop; a caller can enter at any position/heading
 * without resetting its localizer. Positive distances in the plans point out the intake. */
public final class PollenCollectionSequence {
    public enum Kind { FLOWER, SIDE_FLOWER }

    private static PollenHiveSettings.Row row(String key, String label, double initial,
                                             double step, double min, double max) {
        return new PollenHiveSettings.Row(key, label, initial, initial, step, min, max);
    }

    private static final PollenHiveSettings.Row[] FLOWER = {
        // Match 2 (v39): cycle counts and the start stand-off first (changed most), seldom-changed tuning after.
        row("shakes", "Left-right cycles", 3, 1, 0, 8),
        row("repeats", "Cleanup forward/back cycles", 2, 1, 0, 8),
        row("gap", "Start to fully inserted mark cm", 29, 1, 4, 100),
        row("amplitude", "Travel each side of center cm", 3.5, .5, 2, 12),
        // Own key since v35, so the old saved 0.40-0.50 "sidePower" no longer slows the swings:
        // the drive team asked for at least 50 % more swing speed to empty the flower (0.50 -> 0.75; v72: 0.90).
        row("shakePower", "Swing sideways power", .90, .05, .10, .90),
        row("creep", "Switch to seating power this many cm short", 3, .5, 0, 10),
        // 2026-11-19 secondary trace: the flower took 8.7 s. Faster approach and withdrawal (v35).
        row("inPower", "Approach power", .40, .05, .10, .60),
        row("lower", "Let drainer lower s", .4, .1, .1, 2),
        row("seatPower", "Final wall approach power", .15, .01, .05, .35),
        row("back", "Full withdrawal cm", 18, 1, 4, 60),
        row("stroke", "Cleanup forward stroke cm", 7, 1, 2, 40),
        row("outPower", "Withdrawal / cleanup power", .40, .05, .10, .60),
        row("hold", "Final intake dwell s", 1, .1, 0, 3),
        row("intake", "Intake power", 1, .05, .05, 1),
    };
    // Use the identical flower moves. Only the untested side approach gets travel limits.
    // From the lineup, v73 advanced about 18 cm on the end wall. The model predicts 29 cm.
    private static final PollenHiveSettings.Row[] SIDE_FLOWER = java.util.Arrays.copyOf(FLOWER, FLOWER.length + 2);
    static {
        SIDE_FLOWER[FLOWER.length] = row("minInsertCm", "Minimum flower approach cm", 12, 1, 1, 35);
        SIDE_FLOWER[FLOWER.length + 1] = row("maxInsertCm", "Maximum flower approach cm", 33, 1, 5, 50);
    }
    static PollenHiveSettings.Row[] rows(Kind kind) {
        if (kind == Kind.SIDE_FLOWER) return SIDE_FLOWER;
        return FLOWER;
    }

    public static PollenHiveSettings.Values settings(Kind kind) {
        return new PollenHiveSettings.Values(rows(kind), false);
    }

    public static void validate(Kind kind, PollenHiveSettings.Values s) {
        if (s.rows != rows(kind))
            throw new IllegalArgumentException("Wrong collection profile");
        for (int i = 0; i < s.rows.length; i++) {
            PollenHiveSettings.Row r = s.rows[i];
            double v = s.v[i];
            if (!Double.isFinite(v) || v < r.min || v > r.max)
                throw new IllegalArgumentException("Out of range: " + r.label);
        }
        count(s, "shakes");
        count(s, "repeats");
        if (kind == Kind.SIDE_FLOWER && s.get("minInsertCm") >= s.get("maxInsertCm"))
            throw new IllegalArgumentException("Minimum flower approach must be below maximum");
        if (s.get("creep") >= s.get("gap"))
            throw new IllegalArgumentException("Seating distance must be shorter than the start gap");
        if (s.get("repeats") > 0 && s.get("stroke") >= s.get("back"))
            throw new IllegalArgumentException("Cleanup stroke must stay short of full insertion");
    }

    private static int count(PollenHiveSettings.Values s, String key) {
        double n = s.get(key);
        if (n != Math.rint(n)) throw new IllegalArgumentException(key + " requires a whole number");
        return (int)n;
    }

    public static final class Output {
        public double forward, strafe, turn, intake;
        public boolean drainerDown, done;
        public String phase, fault, contactLimit, note;
    }
    /** v73: every 2026-12-11 approach hit its stop after 0.7 s, then pushed for another 0.7 s. */
    static final double APPROACH_BLOCKED_S = .35;
    private enum Stage { APPROACH, SEAT, SHAKE, WITHDRAW, CLEANUP, DONE, FAULT }
    private final Kind kind;
    private final PollenHiveSettings.Values s;
    private Stage stage;
    private PollenHiveMotion motion;
    private final double heading;
    private double anchorX, anchorY, previous = Double.NaN;
    private final double entryX, entryY;
    private String fault;

    public PollenCollectionSequence(Kind kind, PollenHiveSettings.Values settings,
                                    double entryX, double entryY, double entryHeading) {
        validate(kind, settings);
        if (!Double.isFinite(entryX) || !Double.isFinite(entryY) || !Double.isFinite(entryHeading))
            throw new IllegalArgumentException("Invalid collection entry pose");
        this.kind = kind;
        s = settings(kind);
        System.arraycopy(settings.v, 0, s.v, 0, s.v.length);
        this.entryX = entryX;
        this.entryY = entryY;
        anchorX = entryX;
        anchorY = entryY;
        heading = entryHeading;
        stage = Stage.APPROACH;
        motion = route(stage);
    }

    // Offsets are cm forward/left in the physical robot's orientation at entry.
    private PollenHiveRoute.Node node(String name, double forward, double left, double power, double dwell) {
        double[] offset = routeVector(forward / 2.54, left / 2.54);
        return new PollenHiveRoute.Node(name, anchorX + offset[0], anchorY + offset[1],
                Math.toDegrees(heading), power, false, true, dwell);
    }

    /** A flower swing leg: same target as node(), braking later so the swing power is reached. */
    private PollenHiveRoute.Node swing(String name, double left, double power) {
        double[] offset = routeVector(0, left / 2.54);
        return new PollenHiveRoute.Node(name, anchorX + offset[0], anchorY + offset[1],
                Math.toDegrees(heading), power, false, true, 0, true);
    }

    private double[] routeVector(double forward, double left) {
        double[] offset = PollenFacing.routePose(forward, left, 0);
        double c = Math.cos(heading), sin = Math.sin(heading);
        return new double[]{c * offset[0] - sin * offset[1], sin * offset[0] + c * offset[1]};
    }

    private PollenHiveRoute.Node wallDrive(String name, double forward, double left, double power) {
        double[] direction = routeVector(forward, left);
        return new PollenHiveRoute.Node(name, direction[0], direction[1],
                Math.toDegrees(heading), power, false, true, 0);
    }

    private PollenHiveMotion route(Stage part) {
        List<PollenHiveRoute.Node> nodes = new ArrayList<>();
        double out = s.get("outPower");
        PollenHiveMotion.Contact contact = PollenHiveMotion.Contact.STRICT;
        if (part == Stage.APPROACH) {
            contact = PollenHiveMotion.Contact.ALLOWED;
            nodes.add(node("Lower drainer", 0, 0, 0, s.get("lower")));
            nodes.add(node("Approach flower", s.get("gap") - s.get("creep"), 0, s.get("inPower"), 0));
        } else if (part == Stage.SEAT) {
            contact = PollenHiveMotion.Contact.DRIVE_UNTIL_BLOCKED;
            nodes.add(wallDrive("Seat drainer", 1, 0, s.get("seatPower")));
        } else if (part == Stage.SHAKE) {
            contact = PollenHiveMotion.Contact.ALLOWED;
            for (int i = 1; i <= count(s, "shakes"); i++) {
                nodes.add(swing("Left " + i, s.get("amplitude"), s.get("shakePower")));
                nodes.add(swing("Right " + i, -s.get("amplitude"), s.get("shakePower")));
            }
            if (count(s, "shakes") > 0) nodes.add(swing("Center drainer", 0, s.get("shakePower")));
        } else if (part == Stage.WITHDRAW) {
            nodes.add(node("Withdraw drainer", -s.get("back"), 0, out, 0));
        } else {
            double back = s.get("back");
            for (int i = 1; i <= count(s, "repeats"); i++) {
                nodes.add(node("Ingest forward " + i, -back + s.get("stroke"), 0, out, 0));
                nodes.add(node("Back out " + i, -back, 0, out, 0));
            }
            if (s.get("hold") > 0) nodes.add(node("Finish ingesting", -back, 0, 0, s.get("hold")));
        }
        PollenHiveMotion m = new PollenHiveMotion(nodes.toArray(new PollenHiveRoute.Node[0]), contact);
        return part == Stage.APPROACH ? m.contactAfter(APPROACH_BLOCKED_S) : m;
    }

    private void startMove(Stage next, double x, double y) {
        anchorX = x;
        anchorY = y;
        stage = next;
        motion = route(stage);
    }

    /** The control loop missed this many seconds: carry on with the same step. */
    void skip(double seconds) { previous = Double.NaN; motion.skip(seconds); }

    /** Time is monotonic seconds. A fault, STOP or DONE latches zero drive/intake and drainer up. */
    public Output tick(double now, double x, double y, double h, boolean odometryReady) {
        if (stage == Stage.DONE || stage == Stage.FAULT) return status();
        if (!odometryReady || !Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(h))
            return fail("Pinpoint not ready or invalid pose");
        if (!Double.isFinite(now) || now < previous || now - previous > .25) return fail("Motion loop stalled");
        previous = now;
        PollenHiveMotion.Output m = motion.tick(now, x, y, h);
        if (kind == Kind.SIDE_FLOWER && (stage == Stage.APPROACH || stage == Stage.SEAT)) {
            double cm = 2.54 * travel(entryX, entryY, x, y, 1, 0);
            if (cm >= s.get("maxInsertCm") || (m.contactLimit && cm < s.get("minInsertCm")))
                return fail(String.format(java.util.Locale.US, "Side flower out of range at %.1f cm, withdrawing", cm));
            if (m.contactLimit) m.detail += String.format(java.util.Locale.US, " insertion_cm=%.1f", cm);
        }
        if (m.fault != null) return fail(m.detail.isEmpty() ? m.fault : m.fault + " | " + m.detail);
        if ((stage == Stage.APPROACH || stage == Stage.SEAT) && m.contactLimit) {
            startMove(Stage.SHAKE, x, y);
            // Make the side insertion distance part of a logged phase transition.
            if (kind == Kind.SIDE_FLOWER) m.phase = stage.name();
        }
        if (m.done) {
            switch (stage) {
                case APPROACH: startMove(Stage.SEAT, x, y); break;
                case SHAKE:
                    // A constrained drainer may still be off center. Pull straight out from there.
                    startMove(Stage.WITHDRAW, x, y);
                    break;
                case WITHDRAW: stage = Stage.CLEANUP; motion = route(stage); break;
                default: stage = Stage.DONE; break;
            }
            return status();
        }
        Output o = status();
        o.phase = m.phase;
        o.forward = m.forward;
        o.strafe = m.strafe;
        o.turn = m.turn;
        if (m.contactLimit) o.contactLimit = m.detail;
        return o;
    }

    // Project the displacement on the intended axis. Sliding along a wall does not count.
    private double travel(double x0, double y0, double x, double y, double forward, double left) {
        double[] direction = routeVector(forward, left);
        return (x - x0) * direction[0] + (y - y0) * direction[1];
    }

    public Output stop() {
        if (stage != Stage.FAULT) stage = Stage.DONE;
        return status();
    }

    private Output fail(String reason) {
        fault = reason;
        stage = Stage.FAULT;
        return status();
    }

    private Output status() {
        Output o = new Output();
        o.phase = stage.name();
        o.done = stage == Stage.DONE;
        o.fault = fault;
        if (!o.done && fault == null) {
            o.intake = 1;
            o.drainerDown = true;
        }
        return o;
    }
}
