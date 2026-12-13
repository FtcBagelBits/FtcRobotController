package org.firstinspires.ftc.teamcode.pollen;

import java.util.Locale;

/**
 * Every TeleOp shot, with how many balls SCORED, marked by the driver on gamepad 1's D-pad.
 *
 * The recording already knows where the robot was, how far the camera said the hive was and how
 * fast the flywheel was set for each shot. What no sensor knows is whether the balls went in. So:
 *
 *   - Each volley (R1 or Circle) becomes shot n=1, 2, 3... when feeding starts: a SHOT row.
 *   - When feeding stops: a SHOT_END row with the launcher's dip count (an estimate of balls
 *     launched, PollenLauncherWatch).
 *   - D-pad RIGHT = one more ball scored on the latest shot, D-pad LEFT = one fewer. The first
 *     tap on a shot sets it to 1 (RIGHT) or 0 (LEFT, a miss). Every tap writes a SHOT_RESULT row;
 *     the last one for a shot counts. The gamepad blips once per ball scored (a long buzz for 0).
 *     PollenBot TeleOp uses D-pad LEFT/RIGHT for nothing else after START (UP/DOWN nudge the
 *     drainer); Calibration Hive Aim uses them to pick camera or odometry, so it does not mark.
 *
 * tools/shot-chart.py turns these rows into scored-per-shot by distance and flywheel speed: the
 * data the Circle slope (ticks/s per inch, still a guess) and the green range of the controller
 * light (PollenShotLight) need. Rows are short so the run history (runs/, notes cut at 200
 * characters) keeps them whole.
 *
 * Recording only: nothing here changes how the robot drives or shoots. Pure Java.
 */
public final class PollenShotLog {
    /** Most balls one shot can be marked with. */
    public static final int MAX_SCORED = 6;

    private int n;
    private String how = "", source = "none";
    private double distanceIn = Double.NaN, targetTps = Double.NaN;
    private int scored = -1, dips = -1;
    private boolean open;
    private boolean upWas, downWas;

    /**
     * Feeding just started. how = "r1" or "circle"; distance (inches, NaN = unknown) and its
     * source ("camera", "odometry", "none"); x, y, heading = route pose (NaN without odometry).
     * Returns the SHOT row.
     */
    public String start(String how, double distanceIn, String source, double targetTps,
            double xIn, double yIn, double headingDeg, double volts) {
        n++; open = true; scored = -1; dips = -1;
        this.how = how; this.distanceIn = distanceIn; this.targetTps = targetTps;
        this.source = Double.isFinite(distanceIn) ? source : "none";
        return String.format(Locale.US, "SHOT n=%d how=%s distance_in=%s source=%s target_tps=%.0f x_in=%s y_in=%s heading_deg=%s battery_v=%s",
                n, how, fmt(distanceIn, 1), this.source, targetTps, fmt(xIn, 1), fmt(yIn, 1), fmt(headingDeg, 1), fmt(volts, 2));
    }

    /** Feeding stopped. dips = launcher dips counted in the volley. Returns the SHOT_END row, or
     * null when no shot is open. */
    public String end(double feedSeconds, int dips, double minPct) {
        if (!open) return null;
        open = false; this.dips = dips;
        return String.format(Locale.US, "SHOT_END n=%d feed_s=%.2f dips=%d min_pct=%s", n, feedSeconds, dips, fmt(minPct, 1));
    }

    /**
     * Every loop with the D-pad: more = RIGHT, fewer = LEFT. Acts once per press. Returns the
     * SHOT_RESULT row when the count changed, else null. Before the first shot, taps do nothing.
     */
    public String buttons(boolean more, boolean fewer) {
        boolean upPress = more && !upWas && !fewer, downPress = fewer && !downWas && !more;
        upWas = more; downWas = fewer;
        if (n == 0 || !(upPress || downPress)) return null;
        if (upPress) scored = scored < 0 ? 1 : Math.min(MAX_SCORED, scored + 1);
        else scored = scored < 0 ? 0 : Math.max(0, scored - 1);
        return String.format(Locale.US, "SHOT_RESULT n=%d scored=%d how=%s distance_in=%s source=%s target_tps=%.0f dips=%s",
                n, scored, how, fmt(distanceIn, 1), source, targetTps, dips < 0 ? "NaN" : String.valueOf(dips));
    }

    /** Balls marked scored on the latest shot (-1 = not marked yet). */
    public int scored() { return scored; }
    /** The latest shot's number (0 = no shot yet). */
    public int shots() { return n; }

    /** One line for the Driver Hub. */
    public String screen() {
        if (n == 0) return "no shot yet (D-pad RIGHT/LEFT = balls scored +/-)";
        return String.format(Locale.US, "shot %d (%s, %s in %s, %.0f ticks/s): %s | D-pad RIGHT +1, LEFT -1",
                n, how, fmt(distanceIn, 0), source, targetTps, scored < 0 ? "scored ?" : "scored " + scored);
    }

    private static String fmt(double v, int places) {
        return Double.isFinite(v) ? String.format(Locale.US, "%." + places + "f", v) : "NaN";
    }
}
