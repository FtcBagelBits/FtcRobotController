package org.firstinspires.ftc.teamcode.pollen;

/**
 * Agitator back-off at spin-up (TeleOp INIT row, OFF by default: 0 s).
 *
 * The drive team sees the FIRST ball of a volley fall out weakly (Jerome, meet 3 ideas). One
 * possible cause, NOT confirmed: between shots the right trigger runs the agitator (at half the
 * trigger), which can leave a ball pressed against the stopped flywheel; when the flywheel spins
 * up it rolls that ball out slowly. With a back-off time above 0, every new spin-up (R1 pressed,
 * or a Circle shot) first runs the agitator BACKWARDS at POWER for that long, pulling the ball
 * away from the wheel, and feeding cannot start until it is over.
 *
 * Check the cause first: slow-motion video of trigger intake, then R1. If the first ball is
 * already touching the wheel, try 0.15-0.25 s here and compare the first ball's flight.
 * Pure Java.
 */
public final class PollenAgitatorBackOff {
    /** Agitator power while backing off (negative = away from the launcher). */
    public static final double POWER = -0.5;
    public static final double MAX_SECONDS = .5, STEP_SECONDS = .05;

    private final double seconds;
    private double until = Double.NEGATIVE_INFINITY;

    /** @param seconds back-off time per spin-up; 0 = off. */
    public PollenAgitatorBackOff(double seconds) { this.seconds = Math.max(0, Math.min(MAX_SECONDS, seconds)); }

    public boolean enabled() { return seconds > 0; }
    /** A new spin-up started now. */
    public void start(double now) { if (enabled()) until = now + seconds; }
    /** Stop backing off (the driver let go, or reversed the launcher). */
    public void cancel() { until = Double.NEGATIVE_INFINITY; }
    /** Is the agitator backing off now? While it is, nothing may start feeding. */
    public boolean active(double now) { return now < until; }
    /** The agitator command: POWER while backing off, else the normal command. */
    public double agitator(double now, double normal) { return active(now) ? POWER : normal; }
    public double seconds() { return seconds; }
}
