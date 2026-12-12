package org.firstinspires.ftc.teamcode.pollen;

import java.util.Locale;

/**
 * Did the servo do anything when it was told to move? (v64) Pure Java.
 *
 * A servo reports nothing back, so the position on the screen is only what we asked for. The hub can
 * measure the total current into its servo ports. This compares it just before a command with the
 * highest reading in the second after it. Every servo on the hub shares that measurement.
 */
public final class PollenServoWatch {
    static final double WATCH_SECONDS = 1, FAST_READ_SECONDS = .05, SLOW_READ_SECONDS = .5;
    private double command = Double.NaN, now = Double.NaN, before = Double.NaN, peak = Double.NaN;
    private double changedAt = Double.NEGATIVE_INFINITY, readAt = Double.NEGATIVE_INFINITY;
    private boolean watching;

    /** True when the current should be read in this loop: often just after a command, else rarely. */
    public boolean wantsReading(double t) { return t - readAt >= (watching ? FAST_READ_SECONDS : SLOW_READ_SECONDS) - 1e-6; }
    public void reading(double t, double milliamps) {
        readAt = t; now = milliamps;
        if (watching && Double.isFinite(milliamps)) peak = Double.isNaN(peak) ? milliamps : Math.max(peak, milliamps);
    }
    /** Call every loop with the position sent. Returns true in the loop where it changes. */
    public boolean command(double t, double position) {
        boolean changed = !Double.isNaN(command) && position != command;
        command = position;
        if (changed) {
            if (!watching) before = now; // a quick second press keeps the resting value
            peak = Double.NaN; changedAt = t; watching = true;
        }
        return changed;
    }
    /** One line when the second after a command is over, otherwise null. */
    public String result(double t) {
        if (!watching || t - changedAt < WATCH_SECONDS) return null;
        watching = false;
        return screen();
    }
    public double milliamps() { return now; }
    public double command() { return command; }
    public String screen() {
        return String.format(Locale.US, "now %.0f mA; last move to %.3f: %.0f before, %.0f peak", now, command, before, peak);
    }
}
