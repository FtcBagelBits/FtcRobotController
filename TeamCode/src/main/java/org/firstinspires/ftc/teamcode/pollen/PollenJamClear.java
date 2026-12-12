package org.firstinspires.ftc.teamcode.pollen;

/**
 * Frees a jammed intake or agitator during a match auto (v73; v62 watched the agitator only). Pure Java.
 *
 * 2026-12-11, secondary: the intake locked at the flower, then the agitator locked too. Only the
 * agitator backed up, while the intake kept pushing balls into it, so nothing came free and the
 * battery fell to 9.1 V. Now both back up together. After TRIES in a row the stuck motor rests, so a
 * jam cannot drain the battery the drive needs.
 *
 * - Only full-power commands are watched. The gentle agitator during collection may stall when the
 *   robot is full, and that is fine.
 * - A motor counts only after its encoder has shown real motion: an unplugged encoder cable reads 0.
 */
public final class PollenJamClear {
    static final double WATCH_POWER = .5, MOVING_TPS = 300, STUCK_SECONDS = .35, FREE_SECONDS = .5, REST_SECONDS = 1;
    /** Guesses: harder and longer than the -0.5 for 0.2 s that did not free the 2026-12-11 jam. */
    static final double REVERSE_POWER = -.75, REVERSE_SECONDS = .3;
    static final int TRIES = 3;

    private static final class Watch {
        boolean encoderWorks, moving;
        double stuckSince = Double.NaN, movingSince = Double.NaN, restUntil = Double.NEGATIVE_INFINITY;
        int tries;
        /** True when this motor has just been found stuck. */
        boolean stuck(double now, double wanted, double tps) {
            moving = tps >= MOVING_TPS;
            encoderWorks |= moving && wanted > 0;
            if (wanted < WATCH_POWER || now < restUntil) { stuckSince = movingSince = Double.NaN; return false; }
            if (moving) {
                stuckSince = Double.NaN;
                if (Double.isNaN(movingSince)) movingSince = now;
                if (now - movingSince >= FREE_SECONDS) tries = 0; // a rattle is not free
                return false;
            }
            movingSince = Double.NaN;
            if (!encoderWorks) return false;
            if (Double.isNaN(stuckSince)) stuckSince = now;
            if (now - stuckSince < STUCK_SECONDS) return false;
            stuckSince = Double.NaN;
            if (++tries >= TRIES) { tries = 0; restUntil = now + REVERSE_SECONDS + REST_SECONDS; }
            return true;
        }
    }
    private final Watch agitatorWatch = new Watch(), intakeWatch = new Watch();
    private double agitatorBackUntil = Double.NEGATIVE_INFINITY, intakeBackUntil = Double.NEGATIVE_INFINITY;
    private int count;
    private String note;
    /** What to send to the motors, after update(). */
    public double agitator, intake;

    /** The powers the auto asks for and both measured speeds (forward positive). */
    public void update(double now, double wantAgitator, double agitatorTps, double wantIntake, double intakeTps) {
        if (now >= agitatorBackUntil && now >= intakeBackUntil) {
            boolean a = agitatorWatch.stuck(now, wantAgitator, agitatorTps), i = intakeWatch.stuck(now, wantIntake, intakeTps);
            if (a || i) {
                intakeBackUntil = now + REVERSE_SECONDS;
                // A jammed intake must not interrupt an agitator that is busy feeding the launcher.
                if (a || wantAgitator < WATCH_POWER || !agitatorWatch.moving) agitatorBackUntil = now + REVERSE_SECONDS;
                note = (a && i ? "agitator and intake" : a ? "agitator" : "intake") + " stuck: backing up, try " + ++count;
            }
        }
        agitator = output(now, wantAgitator, agitatorBackUntil, agitatorWatch.restUntil);
        intake = output(now, wantIntake, intakeBackUntil, intakeWatch.restUntil);
    }
    private static double output(double now, double wanted, double backUntil, double restUntil) {
        return wanted <= 0 ? wanted : now < backUntil ? REVERSE_POWER : now < restUntil ? 0 : wanted;
    }
    /** A line for the log when a back-up starts, else null. */
    public String note() { String n = note; note = null; return n; }
    public int count() { return count; }
}
