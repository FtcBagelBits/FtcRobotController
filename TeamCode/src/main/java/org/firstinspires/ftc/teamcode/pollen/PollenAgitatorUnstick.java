package org.firstinspires.ftc.teamcode.pollen;

/**
 * Frees a stuck agitator during a match auto (v62). Pure Java.
 *
 * 2026-12-11, first primary run, EMPTY robot: the agitator stopped turning 0.5 s into the feed, sat
 * at full power for 3.5 s and pulled the battery from 11.7 V down to 8.9 V. When it is told to run
 * forward but does not turn, back it up for a moment and try again. After TRIES in a row, rest
 * between tries so a jam cannot drain the battery the drive needs.
 *
 * Only trusted after the encoder has shown real motion, so an unplugged encoder cable (it reads 0,
 * as in runs before December 10) never interrupts a good volley.
 */
public final class PollenAgitatorUnstick {
    static final double MOVING_TPS = 100, STUCK_SECONDS = .35, REVERSE_SECONDS = .2, REST_SECONDS = 1;
    static final int TRIES = 3;
    private boolean encoderWorks;
    private double stuckSince = Double.NaN, reverseUntil = Double.NEGATIVE_INFINITY, restUntil = Double.NEGATIVE_INFINITY;
    private int tries, total;

    /** The power to send, given the power the auto asks for and the measured speed. */
    public double power(double now, double wanted, double ticksPerSecond) {
        boolean moving = Math.abs(ticksPerSecond) >= MOVING_TPS;
        encoderWorks |= moving && wanted > 0;
        if (wanted <= 0) { stuckSince = Double.NaN; reverseUntil = restUntil = Double.NEGATIVE_INFINITY; return wanted; }
        if (now < reverseUntil) return PollenAgitatorBackOff.POWER;
        if (now < restUntil) return 0;
        if (ticksPerSecond >= MOVING_TPS) { stuckSince = Double.NaN; tries = 0; return wanted; }
        if (!encoderWorks) return wanted;
        if (Double.isNaN(stuckSince)) stuckSince = now;
        if (now - stuckSince < STUCK_SECONDS) return wanted;
        stuckSince = Double.NaN; total++;
        reverseUntil = now + REVERSE_SECONDS;
        if (++tries >= TRIES) { tries = 0; restUntil = reverseUntil + REST_SECONDS; }
        return PollenAgitatorBackOff.POWER;
    }
    /** How many times it has backed up this run. */
    public int count() { return total; }
}
