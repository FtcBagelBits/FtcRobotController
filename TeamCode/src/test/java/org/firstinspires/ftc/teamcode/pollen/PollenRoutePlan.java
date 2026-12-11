package org.firstinspires.ftc.teamcode.pollen;

import java.util.Locale;

/** Prints what a hive auto will drive, before anyone runs it on the robot:
 * the collection trip out and back (with the turnarounds and where they land), the time budgets,
 * and a simulated run (PollenOdometryTest.SimRobot, PollenHiveTest's fake camera).
 *
 * Run it with: bash tools/ftc.sh routes [MODE] [TIP_SECONDS]
 * MODE: primary-angled (default set prints all), secondary-angled, primary, secondary, primary-fast.
 * TIP_SECONDS: when our cell goes UP in the simulation (default 0 = UP from the start).
 * Positions are inches from START in route directions (forward = toward the hive, left), headings
 * in degrees. The simulation is a model: real turns, contact and timing differ. Default INIT rows. */
public final class PollenRoutePlan {
    private PollenRoutePlan() { }

    static final String[] MODES = {"primary-angled", "secondary-angled", "primary", "secondary", "primary-fast"};

    static PollenHiveRoute route(String mode) {
        PollenHiveRoute c;
        switch (mode) {
            case "primary-angled": c = new PollenHiveRoute(false, false, false, true); break;
            case "secondary-angled": c = new PollenHiveRoute(true, false, false, true); break;
            case "primary": c = new PollenHiveRoute(false); break;
            case "secondary": c = new PollenHiveRoute(true); break;
            case "primary-fast": c = new PollenHiveRoute(false, false, true); break;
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
                c.collectionReturn(entry.x, entry.y, PollenFacing.COLLECT_HEADING_RAD)));
        b.append(String.format(Locale.US, "Budgets: pickup trip %.1f s, collection estimate %.1f s%n",
                c.pickupTripSeconds(), c.collectionEstimate()));
        b.append(String.format(Locale.US, "Simulated run (our cell UP from %.1f s):%n", tipSeconds));
        b.append(simulate(c, mode.startsWith("secondary"), tipSeconds));
        return b.toString();
    }

    static String simulate(PollenHiveRoute c, boolean secondary, double tipSeconds) {
        StringBuilder b = new StringBuilder();
        PollenHiveAuto auto = new PollenHiveAuto(c, PollenHiveTest.hive());
        auto.start(0);
        PollenOdometryTest.SimRobot robot = new PollenOdometryTest.SimRobot();
        if (!secondary) robot.leftLimit = PollenFieldGeometry.END_WALL_INCHES - 9 + PollenFieldGeometry.PRIMARY_START_X_INCHES;
        PollenHiveAuto.Output o = null;
        String last = "";
        for (int i = 1; i <= 1501; i++) {
            double t = i * .02;
            IsHiveReadyForShot.Frame frame = t >= tipSeconds ? PollenHiveTest.frame(t, true) : new IsHiveReadyForShot.Frame(t);
            o = auto.tick(t, frame, robot.x, robot.y, robot.h, o == null ? 0 : o.launcher, true);
            if (!o.phase.equals(last)) {
                b.append(String.format(Locale.US, "  %5.2f s  %-40s at fwd %5.1f left %5.1f heading %5.0f  | %s%n",
                        t, o.phase, robot.x, robot.y, Math.toDegrees(PollenOdometryDrive.wrap(robot.h)), o.reason));
                last = o.phase;
            }
            robot.step(o.forward, o.strafe, o.turn, false, .02);
            if (secondary && o.phase.startsWith("FLOWER") && robot.x < 5.1) { robot.x = 5.1; robot.vf = 0; }
            if (o.finished) break;
        }
        b.append("  end: ").append(o.reason).append('\n');
        return b.toString();
    }

    public static void main(String[] args) {
        String only = args.length > 0 ? args[0] : null;
        if (only != null && !java.util.Arrays.asList(MODES).contains(only)) {
            System.err.println("Unknown mode " + only + "; use one of " + String.join(", ", MODES));
            System.exit(2);
        }
        double tip = args.length > 1 ? Double.parseDouble(args[1]) : 0;
        for (String mode : MODES) {
            if (only != null && !only.equals(mode)) continue;
            System.out.println(plan(mode, tip));
        }
    }
}
