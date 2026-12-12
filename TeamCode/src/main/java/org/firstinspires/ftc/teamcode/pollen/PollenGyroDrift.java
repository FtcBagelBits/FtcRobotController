package org.firstinspires.ftc.teamcode.pollen;

/**
 * Spots a gyro that "turns" while the robot stands still (v72). Pure Java.
 *
 * If the robot is moved while the Pinpoint calibrates, the heading then creeps at a constant rate.
 * On 2026-12-11 it crept 4 degrees per second: INIT kept waiting for the robot to be still, START
 * began with the drift, and the auto missed the flower and never parked. A person turning the robot by hand
 * never holds a rate this constant, so three matching half-second rates in a row mean drift.
 */
public final class PollenGyroDrift {
    static final double WINDOW_S = .5, MIN_DEG_PER_S = .5, SAME_WITHIN_DEG_PER_S = .5;
    static final int WINDOWS = 3;
    private final double[] rates = new double[WINDOWS];
    private int count;
    private double startAt = Double.NaN, startHeading;

    /** Call every INIT loop with the raw heading. True: calibrate the gyro again now. */
    public boolean update(double now, double headingRad) {
        if (!Double.isFinite(headingRad)) { reset(); return false; }
        if (Double.isNaN(startAt)) { startAt = now; startHeading = headingRad; return false; }
        double dt = now - startAt;
        if (dt < WINDOW_S) return false;
        double rate = Math.toDegrees(PollenOdometryDrive.wrap(headingRad - startHeading)) / dt;
        startAt = now; startHeading = headingRad;
        rates[count++ % WINDOWS] = rate;
        if (count < WINDOWS) return false;
        double low = Double.POSITIVE_INFINITY, high = Double.NEGATIVE_INFINITY;
        for (double r : rates) { low = Math.min(low, r); high = Math.max(high, r); }
        return high - low <= SAME_WITHIN_DEG_PER_S && (low >= MIN_DEG_PER_S || high <= -MIN_DEG_PER_S);
    }
    public void reset() { count = 0; startAt = Double.NaN; }
}
