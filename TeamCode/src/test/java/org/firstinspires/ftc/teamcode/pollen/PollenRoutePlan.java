package org.firstinspires.ftc.teamcode.pollen;

import java.util.Locale;

/** Prints what a hive auto will drive, before anyone runs it on the robot:
 * the collection trip out and back (with the turnarounds and where they land), the time budgets,
 * and a simulated run (PollenOdometryTest.SimRobot, PollenHiveTest's fake camera).
 *
 * Run it with: bash tools/ftc.sh routes [MODE] [TIP_SECONDS|sweep [WORKING_S IDLE_S]]
 * MODE: primary-angled (omit mode to print all), secondary-angled, primary, secondary, primary-fast,
 * primary-garden-angled, primary-side-flower.
 * TIP_SECONDS: when our cell goes UP in the simulation (default 0 = UP from the start).
 * Positions are inches from START in route directions (forward = toward the hive, left), headings
 * in degrees. The simulation is a model: real turns, contact and timing differ. Default INIT rows. */
public final class PollenRoutePlan {
    private PollenRoutePlan() { }

    static final String[] MODES = {"primary-angled", "secondary-angled", "primary", "secondary", "primary-fast",
            "primary-garden-angled", "primary-side-flower"};

    static PollenHiveRoute route(String mode) {
        PollenHiveRoute c;
        switch (mode) {
            case "primary-angled": c = new PollenHiveRoute(false, false, false, true); break;
            case "secondary-angled": c = new PollenHiveRoute(true, false, false, true); break;
            case "primary": c = new PollenHiveRoute(false); break;
            case "secondary": c = new PollenHiveRoute(true); break;
            case "primary-fast": c = new PollenHiveRoute(false, false, true); break;
            case "primary-garden-angled": c = new PollenHiveRoute(false, false, false, true, PollenHiveRoute.Pickup.ANGLED_GARDEN); break;
            case "primary-side-flower": c = new PollenHiveRoute(false, false, false, true, PollenHiveRoute.Pickup.SIDE_FLOWER); break;
            default: throw new IllegalArgumentException("Unknown mode " + mode + "; use one of " + String.join(", ", MODES));
        }
        c.selectMatchAlliance(false);
        return c;
    }

    static String legs(String title, PollenHiveRoute.Node[] nodes) {
        StringBuilder b = new StringBuilder(title).append('\n');
        for (PollenHiveRoute.Node n : nodes)
            b.append(String.format(Locale.US, "  %-24s fwd %6.1f  left %6.1f  heading %5.0f  %s power %.2f%n",
                    n.name, n.x, n.y, Math.toDegrees(n.h), n.turn ? "TURN " : "move ", n.power));
        return b.toString();
    }

    /** One mode's plan as text. Throws if the default rows fail INIT validation. */
    static String plan(String mode, double tipSeconds) {
        PollenHiveRoute c = route(mode);
        StringBuilder b = new StringBuilder();
        b.append("=== ").append(mode).append(" (build ").append(PollenConfig.BUILD).append(", default rows) ===\n");
        c.validateForStart(true);
        PollenHiveRoute.Node[] out = c.collectionOutbound();
        PollenHiveRoute.Node entry = out[out.length - 1];
        b.append(legs("Out to collection (from the shot spot):", out));
        b.append(legs("Back from the collection entry (still turned around):",
                c.collectionReturn(entry.x, entry.y, c.collectHeading())));
        b.append(String.format(Locale.US, "Budgets: pickup trip %.1f s, collection estimate %.1f s%n",
                c.pickupTripSeconds(), c.collectionEstimate()));
        b.append(String.format(Locale.US, "Park by %.1f working / %.1f idle, drive estimate %.2f s%n",
                c.activeParkAt(), c.idleParkAt(), c.collectionParkSeconds()));
        b.append(String.format(Locale.US, "Simulated run (our cell UP from %.1f s):%n", tipSeconds));
        Run run = simulate(c, tipSeconds, Double.POSITIVE_INFINITY, b);
        b.append("  Second feed commanded ").append(seconds(run.secondFeed)).append(" of ")
                .append(seconds(c.feedDuration(true, true))).append(" s (10 Hz camera)\n");
        return b.toString();
    }

    /** Observed commands only. Never infer the ball count from a phase, a timer or a motor. */
    static final class Run {
        double first = Double.NaN, pickup = Double.NaN, second = Double.NaN, done = Double.NaN;
        double secondFeed, parkStart = Double.NaN;
        String plan = "-";
        boolean parked;
        String endReason = "incomplete";

        void observe(double t, PollenHiveAuto.Output o) {
            if (o.feed && o.agitator > 0 && o.launcher > 0) {
                if (o.phase.equals("FIRST") && Double.isNaN(first)) first = t;
                if (o.phase.equals("SECOND")) {
                    if (Double.isNaN(second)) second = t;
                    secondFeed += STEP;
                }
            }
            if (Double.isNaN(pickup) && o.intake > 0 &&
                    ((o.phase.startsWith("FLOWER: Left ") && o.drainerDown)
                    || o.phase.startsWith("GARDEN: Inward pass "))) pickup = t;
            if (Double.isNaN(parkStart) && o.phase.startsWith("PARK:")) {
                parkStart = t;
                plan = o.decision.contains("park_plan=idle") ? "idle" : "work";
            }
            if (o.finished) {
                done = t;
                endReason = o.reason;
                parked = o.reason.equals("Finished departure");
            }
        }
    }

    private static final double STEP = .02;

    // A single completed hive tip lowers the Primary cell and raises the Secondary cell.
    static Run oneTip(String mode, double tip) {
        return oneTip(route(mode), tip);
    }

    static Run oneTip(PollenHiveRoute c, double tip) {
        c.validateForStart(true);
        return c.secondary ? simulate(c, tip, Double.POSITIVE_INFINITY, null)
                           : simulate(c, 0, tip, null);
    }

    private static String seconds(double t) {
        return Double.isFinite(t) ? String.format(Locale.US, "%.2f", t) : "-";
    }

    static String sweep(String mode, String[] args) {
        PollenHiveRoute c = route(mode);
        if (args.length == 4) {
            c.v[c.values.index("parkActiveAt")] = Double.parseDouble(args[2]);
            c.v[c.values.index("parkIdleAt")] = Double.parseDouble(args[3]);
        } else if (args.length != 2) throw new IllegalArgumentException("Use sweep [WORKING_S IDLE_S]");
        c.validateForStart(true);
        StringBuilder b = new StringBuilder(mode + " / " + PollenConfig.BUILD
                + " / RED, work by " + c.activeParkAt() + ", idle by " + c.idleParkAt() + " s, 10 Hz camera, ideal flywheel, seconds from START\n"
                + "Tip raises Secondary and lowers Primary. No further tips. Never = no tip.\n"
                + "    Tip   Feed 1   Pickup   Feed 2   Feed 2 on (s)   Plan   Park start   Park done\n");
        for (double tip : new double[]{0, 4, 6, 7, 8, 9, 10, 11, 12, 15, 19, 23, Double.POSITIVE_INFINITY}) {
            Run r = oneTip(c, tip);
            b.append(String.format(Locale.US, "%7s %8s %8s %8s %15s %6s %12s %11s%n",
                    Double.isFinite(tip) ? seconds(tip) : "Never", seconds(r.first), seconds(r.pickup),
                    seconds(r.second), seconds(r.secondFeed), r.plan, seconds(r.parkStart), r.parked ? seconds(r.done) : "CHECK " + r.endReason));
        }
        return b.append("Pickup = first powered inward garden pass or lateral flower stroke. - = not observed.\n"
                + "Feed = volley commands only, excluding clear-out. Park done = route finished.\n"
                + "No ball counts, scoring or physical park verified. Treat an uncertain load as full.\n").toString();
    }

    /** The flower stops the drainer, whichever wall the flower is on. */
    static void flowerStops(PollenHiveRoute c, PollenHiveAuto.Output o, PollenOdometryTest.SimRobot robot) {
        flowerStops(c, o, robot, 5.1);
    }

    private static void flowerStops(PollenHiveRoute c, PollenHiveAuto.Output o, PollenOdometryTest.SimRobot robot, double gap) {
        if (!o.phase.startsWith("FLOWER")) return;
        double sideStop = PollenFieldGeometry.END_WALL_INCHES + c.startXInches() - PollenFieldGeometry.ROBOT_HALF_INCHES - gap;
        if (c.secondary && robot.x < gap) { robot.x = gap; robot.vf = 0; }
        if (!c.secondary && robot.y > sideStop) { robot.y = sideStop; robot.vf = 0; }
    }

    /** A wall takes away only the speed into it (field direction nx, ny), not the speed along it. */
    private static void wall(PollenOdometryTest.SimRobot r, double nx, double ny) {
        double c = Math.cos(r.h), s = Math.sin(r.h), vx = c * r.vf - s * r.vl, vy = s * r.vf + c * r.vl;
        double into = Math.max(0, vx * nx + vy * ny);
        vx -= into * nx; vy -= into * ny;
        r.vf = c * vx + s * vy; r.vl = -s * vx + c * vy;
    }

    /** Stop the corners of the 18-inch square at each wall, even when the robot is turned. */
    static double gardenWalls(PollenHiveRoute c, PollenOdometryTest.SimRobot r) {
        double extra = 9 * (Math.abs(Math.cos(r.h)) + Math.abs(Math.sin(r.h)) - 1);
        double sideLimit = PollenFieldGeometry.END_WALL_INCHES + c.startXInches() - 9 - extra;
        double press = Math.max(0, r.y - sideLimit);
        if (press > 0) { r.y = sideLimit; wall(r, 0, 1); }
        if (r.x < extra) { r.x = extra; wall(r, -1, 0); }
        return press;
    }

    private static Run simulate(PollenHiveRoute c, double upFrom, double upUntil, StringBuilder b) {
        return simulate(c, upFrom, upUntil, b, 10, 5.1);
    }

    static Run simulate(PollenHiveRoute c, double upFrom, double upUntil, StringBuilder b, int cameraHz, double gap) {
        Run run = new Run();
        int cell = IsHiveReadyForShot.allowedCells(c.secondary, c.side())[0];
        PollenHiveAuto auto = new PollenHiveAuto(c, new IsHiveReadyForShot(PollenHiveTest.M, cell));
        auto.start(0);
        PollenOdometryTest.SimRobot robot = new PollenOdometryTest.SimRobot();
        if (!c.secondary && c.pickup != PollenHiveRoute.Pickup.ANGLED_GARDEN) robot.leftLimit = PollenFieldGeometry.END_WALL_INCHES - 9 + c.startXInches();
        PollenHiveAuto.Output o = null;
        String last = "";
        for (int i = 1; i <= 1501; i++) {
            double t = i * STEP;
            // Several control loops can see the same camera result. Only new frames count.
            double stamp = Math.floor(t * cameraHz) / cameraHz;
            double height = stamp >= upFrom && stamp < upUntil ? 49.7 : 35.6;
            IsHiveReadyForShot.Frame frame = new IsHiveReadyForShot.Frame(stamp,
                    PollenHiveTest.tag(cell, height, -2.3, 40, PollenHiveTest.M),
                    PollenHiveTest.tag(cell + 1, height, 2.3, 40, PollenHiveTest.M));
            o = auto.tick(t, auto.checksHive() ? frame : null, robot.x, robot.y, robot.h, o == null ? 0 : o.launcher, true);
            run.observe(t, o);
            if (b != null && o.feed && o.agitator > 0 && (t == run.first || t == run.second))
                b.append("  ").append(seconds(t)).append(" s  ").append(o.phase).append(" feed command begins\n");
            if (b != null && !o.phase.equals(last)) {
                b.append(String.format(Locale.US, "  %5.2f s  %-40s at fwd %5.1f left %5.1f heading %5.0f  | %s%n",
                        t, o.phase, robot.x, robot.y, Math.toDegrees(PollenOdometryDrive.wrap(robot.h)), o.reason));
                if (o.decision.contains("insertion_cm=")) b.append("    ").append(o.decision.substring(o.decision.indexOf("insertion_cm="))).append('\n');
                last = o.phase;
            }
            robot.step(o.forward, o.strafe, o.turn, false, STEP);
            if (c.pickup == PollenHiveRoute.Pickup.ANGLED_GARDEN) gardenWalls(c, robot);
            flowerStops(c, o, robot, gap);
            if (o.finished) break;
        }
        if (b != null) b.append("  end: ").append(o.reason).append('\n');
        return run;
    }

    public static void main(String[] args) {
        String only = args.length > 0 ? args[0] : null;
        if (only != null && !java.util.Arrays.asList(MODES).contains(only)) {
            System.err.println("Unknown mode " + only + "; use one of " + String.join(", ", MODES));
            System.exit(2);
        }
        if (args.length > 1 && "sweep".equals(args[1])) {
            System.out.print(sweep(only, args));
            return;
        }
        if (args.length > 2) throw new IllegalArgumentException("Use MODE sweep WORKING_S IDLE_S");
        double tip = args.length > 1 ? Double.parseDouble(args[1]) : 0;
        for (String mode : MODES) {
            if (only != null && !only.equals(mode)) continue;
            System.out.println(plan(mode, tip));
        }
    }
}
