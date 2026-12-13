package org.firstinspires.ftc.teamcode.pollen;

import java.util.Arrays;
import java.util.Locale;

/**
 * The driver's "can I shoot from here?" light, shown on gamepad 1's own light bar (PS4/PS5-style
 * controllers; a controller without a light just ignores it). No new robot hardware.
 *
 *   GREEN  - the camera sees our hive cell, it is not DOWN, and the camera distance is inside the
 *            green range (TeleOp INIT rows; default 38-52 in, around the two distances seen to
 *            score: about 40 in from the Beta angled spots at 1140 and about 50 in from the
 *            wall start at 1180).
 *   YELLOW - the camera sees our cell but the distance is outside the green range, or the camera
 *            cannot see it right now and only the odometry knows where it is (PollenHiveAnchor).
 *   RED    - our cell reads DOWN, or nobody knows where the hive is (Circle would refuse).
 *
 * The green range is a guess from two points until tools/shot-chart.py has scored-per-shot data
 * by distance (PollenShotLog). "DOWN" uses the camera calibration's strict DOWN band, so an
 * unsure reading never turns the light red by itself.
 *
 * The camera sees the tags in only part of its frames, so a new colour must hold for HOLD_S
 * before the light changes; the light is sent again every RESEND_S in case the Driver Hub
 * missed it. Pure Java: the TeleOp sends the colour (gamepad1.setLedColor).
 */
public final class PollenShotLight {
    public enum Color {
        GREEN(0, 1, 0), YELLOW(1, .55, 0), RED(1, 0, 0);
        public final double r, g, b;
        Color(double r, double g, double b) { this.r = r; this.g = g; this.b = b; }
    }

    public static final double HOLD_S = .25, RESEND_S = 5;
    public static final double DEFAULT_NEAR_IN = 38, DEFAULT_FAR_IN = 52;

    /** What the light should say for one loop, and why. */
    public static final class Reading {
        public final Color color;
        public final String why;
        Reading(Color color, String why) { this.color = color; this.why = why; }
    }

    /**
     * cameraDistanceIn: the camera's distance to our cell (NaN = it cannot see one now).
     * cellState: that cell's UP/DOWN reading this frame. odometryDistanceIn: PollenHiveAnchor's
     * distance (NaN = it has never seen our cell this run).
     */
    public static Reading decide(double cameraDistanceIn, IsHiveReadyForShot.State cellState,
            double odometryDistanceIn, double nearIn, double farIn) {
        if (Double.isFinite(cameraDistanceIn)) {
            if (cellState == IsHiveReadyForShot.State.DOWN) return new Reading(Color.RED, "our cell is DOWN");
            if (cameraDistanceIn >= nearIn && cameraDistanceIn <= farIn)
                return new Reading(Color.GREEN, String.format(Locale.US, "camera %.0f in", cameraDistanceIn));
            return new Reading(Color.YELLOW, String.format(Locale.US, "camera %.0f in: outside %.0f-%.0f", cameraDistanceIn, nearIn, farIn));
        }
        if (Double.isFinite(odometryDistanceIn))
            return new Reading(Color.YELLOW, String.format(Locale.US, "odometry only, %.0f in", odometryDistanceIn));
        return new Reading(Color.RED, "hive not seen this run");
    }

    /** UP/DOWN of one cell in one frame: the median height of that cell's tags (no history). */
    public static IsHiveReadyForShot.State cellState(IsHiveReadyForShot.Frame f, IsHiveReadyForShot.Mount m, int cell) {
        if (f == null || m == null || f.tags == null) return IsHiveReadyForShot.State.UNKNOWN;
        double[] h = new double[f.tags.length];
        int k = 0;
        for (IsHiveReadyForShot.Tag t : f.tags)
            if (t != null && IsHiveReadyForShot.clusterOf(t.id) == cell) h[k++] = m.heightIn(t);
        if (k == 0) return IsHiveReadyForShot.State.UNKNOWN;
        double[] s = Arrays.copyOf(h, k);
        Arrays.sort(s);
        double median = k % 2 == 1 ? s[k / 2] : (s[k / 2 - 1] + s[k / 2]) / 2;
        return m.classify(median);
    }

    private Color shown, candidate;
    private double candidateSince, sentAt = Double.NEGATIVE_INFINITY;
    private String why = "";

    /** Every loop. Returns the colour to send to the controller now, or null (nothing to send). */
    public Color update(double now, Reading r) {
        if (r.color != candidate) { candidate = r.color; candidateSince = now; }
        if (candidate == shown) why = r.why;
        boolean change = shown == null || (candidate != shown && now - candidateSince >= HOLD_S);
        if (change) { shown = candidate; why = r.why; }
        if (change || now - sentAt >= RESEND_S) { sentAt = now; return shown; }
        return null;
    }

    /** One line for the Driver Hub. */
    public String screen() { return shown == null ? "off" : shown + " (" + why + ")"; }
    public Color shown() { return shown; }
}
