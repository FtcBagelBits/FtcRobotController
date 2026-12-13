package org.firstinspires.ftc.teamcode.pollen;

import java.util.Locale;

/**
 * Watches the launcher's measured speed and reports, for each spin-up and volley:
 *   - spin-up: seconds from "go" (target set) until the wheel first reads within READY_BAND of it;
 *   - dips: each time the wheel slows by DIP_TPS while feeding (about one per ball leaving),
 *     how low it went (percent of target) and how long it took to get back within READY_BAND.
 *
 * This is what PIDF tuning needs (Calibration Launcher, TeleOp INIT rows P and F): a better P
 * recovers faster after each ball; a better F reaches the target without overshoot. The dip
 * count is also an ESTIMATE of balls launched per volley, written next to the drive team's
 * "balls scored" (PollenShotLog), never a replacement for it.
 *
 * Dip rule (Codex local session, docs/research/cycle-time.md): a drop of at least DIP_TPS below
 * the running high starts a dip; the dip's low is tracked; the next dip can start once the speed
 * has risen REARM_TPS above that low. On the November 19 traces that found four dips in 10 of 13
 * four-ball volleys. Not checked against video.
 *
 * Pure Java: the OpMode passes the numbers in every loop.
 */
public final class PollenLauncherWatch {
    public static final double DIP_TPS = 60, REARM_TPS = 40;
    /** Within this fraction of the target counts as at speed (same as Circle's band). */
    public static final double READY_BAND = .04;

    private double target, goAt = Double.NaN, spinupS = Double.NaN;
    private boolean feeding;
    private double feedAt, high, low, minMeasured;
    private boolean inDip;
    private double dipStartedAt, lastDipAt;
    private int dips, volleys;
    private double worstRecoverS, lastFeedS = Double.NaN, lastMinPct = Double.NaN;
    private boolean waitingRecovery;
    private String last = "no volley yet";

    /**
     * Every loop. target = what the launcher was told (0 = off; negative = reversing, ignored),
     * measured = encoder ticks/s (NaN = no reading), feeding = balls are being pushed in.
     * Returns one recording line when a volley ends, else null.
     */
    public String tick(double now, double target, double measured, boolean feeding) {
        String done = null;
        if (target <= 0) {
            if (this.feeding) done = endVolley(now);
            this.target = 0; goAt = Double.NaN;
            return done;
        }
        if (target != this.target) {
            // From stopped, or a new speed: the spin-up clock starts again.
            if (this.target <= 0) { goAt = now; spinupS = Double.NaN; }
            this.target = target;
        }
        boolean finite = Double.isFinite(measured);
        if (finite && Double.isNaN(spinupS) && Double.isFinite(goAt) && atSpeed(measured)) spinupS = now - goAt;
        if (feeding && !this.feeding) {
            this.feeding = true; feedAt = now; dips = 0; inDip = false; waitingRecovery = false;
            worstRecoverS = 0; lastDipAt = Double.NaN;
            high = low = minMeasured = finite ? measured : Double.NaN;
        }
        if (!feeding && this.feeding) return endVolley(now);
        if (this.feeding && finite) {
            if (Double.isNaN(high)) high = low = minMeasured = measured;
            minMeasured = Math.min(minMeasured, measured);
            if (!inDip) {
                high = Math.max(high, measured);
                if (measured <= high - DIP_TPS) {
                    inDip = true; low = measured; dips++; dipStartedAt = now; lastDipAt = now - feedAt;
                    waitingRecovery = true;
                }
            } else {
                low = Math.min(low, measured);
                if (measured >= low + REARM_TPS) { inDip = false; high = measured; }
            }
            if (waitingRecovery && atSpeed(measured)) {
                worstRecoverS = Math.max(worstRecoverS, now - dipStartedAt);
                waitingRecovery = false;
            }
        }
        return null;
    }

    private boolean atSpeed(double measured) { return Math.abs(measured - target) <= READY_BAND * target; }

    private String endVolley(double now) {
        feeding = false; volleys++;
        double minPct = target > 0 && Double.isFinite(minMeasured) ? 100 * minMeasured / target : Double.NaN;
        lastFeedS = now - feedAt; lastMinPct = minPct;
        last = String.format(Locale.US, "volley %d: %d dips, low %s%%, %s", volleys, dips, fmt(minPct, 0),
                waitingRecovery ? "still recovering at the end" : "back to speed in " + fmt(worstRecoverS, 2) + " s");
        return String.format(Locale.US, "VOLLEY n=%d target_tps=%.0f spinup_s=%s feed_s=%.2f dips=%d min_pct=%s worst_recover_s=%s unrecovered=%s last_dip_s=%s",
                volleys, target, fmt(spinupS, 2), now - feedAt, dips, fmt(minPct, 1), fmt(worstRecoverS, 2),
                waitingRecovery, fmt(lastDipAt, 2));
    }

    /** Seconds the latest spin-up took to reach the band (NaN = not yet / no reading). */
    public double spinupSeconds() { return spinupS; }
    /** Dips so far in the volley now running, or in the last one. */
    public int dips() { return dips; }
    public boolean feeding() { return feeding; }
    /** The last finished volley's feed time (s) and lowest speed (percent of target). */
    public double lastFeedSeconds() { return lastFeedS; }
    public double lastMinPct() { return lastMinPct; }
    /** One line for the Driver Hub. */
    public String screen() {
        String spin = Double.isNaN(spinupS) ? "spin-up -" : "spin-up " + fmt(spinupS, 2) + " s";
        return feeding ? String.format(Locale.US, "%s | feeding: %d dips so far", spin, dips) : spin + " | " + last;
    }

    private static String fmt(double v, int places) {
        return Double.isFinite(v) ? String.format(Locale.US, "%." + places + "f", v) : "NaN";
    }
}
