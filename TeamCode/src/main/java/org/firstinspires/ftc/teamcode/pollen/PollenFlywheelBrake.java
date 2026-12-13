package org.firstinspires.ftc.teamcode.pollen;

import java.util.Locale;

/**
 * Stops the flywheel after a shot (v68). Pure Java.
 *
 * On 2026-12-11 the weighted wheel coasted for 12-14 s after R1 was released, and 40 % of the intake
 * time happened with it still turning, ready to grab a ball. DELAY_SECONDS after the launcher is
 * switched off (time for the last ball to leave), run it backwards gently until it has nearly stopped.
 * Shooting or L1 cancels the brake at once. A time limit covers a broken speed reading.
 */
public final class PollenFlywheelBrake {
    public static final double DELAY_SECONDS = 1.5;
    /** Reverse motor power. 0.3 draws about as much motor current as a normal spin-up. */
    public static final double POWER = .30;
    /** Slow enough to call stopped: braking further would spin it backwards. */
    static final double STOPPED_TPS = 60;
    static final double MAX_SECONDS = 4;
    /** Nothing may move after the 30 s autonomous period. */
    static final double AUTO_END_SECONDS = 29.9;
    private double shotAt = Double.NaN, brakeAt = Double.NaN, from;
    private String note;

    /** Call every loop. target is the launcher speed asked for (ticks/s).
     * @return 0, or the negative power to run the launcher at instead of a speed. */
    public double power(double now, double target, double measured) {
        if (target != 0) {
            if (!Double.isNaN(brakeAt)) end(now, measured, "cancelled");
            shotAt = target > 0 ? now : Double.NaN;
            return 0;
        }
        if (Double.isNaN(shotAt) || now - shotAt < DELAY_SECONDS) return 0;
        boolean turning = measured > STOPPED_TPS; // false for NaN too
        if (Double.isNaN(brakeAt)) {
            if (!turning) { shotAt = Double.NaN; return 0; }
            brakeAt = now; from = measured;
        }
        if (!turning || now - brakeAt > MAX_SECONDS) {
            end(now, measured, turning ? "TIME LIMIT" : "stopped");
            shotAt = Double.NaN;
            return 0;
        }
        return -POWER;
    }
    /** For a match auto (v69): the same, but never past the end of the autonomous period. */
    public double autoPower(double now, double target, double measured) {
        double p = power(now, target, measured);
        return now < AUTO_END_SECONDS ? p : 0;
    }
    private void end(double now, double measured, String how) {
        note = String.format(Locale.US, "BRAKE %s from_tps=%.0f to_tps=%.0f seconds=%.2f", how, from, measured, now - brakeAt);
        brakeAt = Double.NaN;
    }
    public boolean braking() { return !Double.isNaN(brakeAt); }
    /** One line when a brake ends, for the log; otherwise null. */
    public String note() { String n = note; note = null; return n; }
}
