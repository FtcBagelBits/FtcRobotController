package org.firstinspires.ftc.teamcode.pollen;

import java.util.Locale;

/**
 * Circle in TeleOp (v55): aim at the hive AND shoot, with the flywheel speed set by distance.
 *
 *   1. Circle pressed: the flywheel starts at once toward the base speed (the autos' speed, 1100 ticks/s since v69; 1140 was the speed
 *      that scored from the Beta angled spots). PollenHiveAim turns the robot to the hive.
 *   2. As soon as the distance is known, the flywheel target goes to speedFor(distance). When the
 *      turn finishes, the distance is measured again (camera if it sees our cell, else odometry)
 *      and the target is set for the last time.
 *   3. Feeding starts when the flywheel reads within 4% of that target, or after the TeleOp
 *      spin-up time (the same backup as R1, PollenFeedRule), and runs for the feed time.
 *   4. Then the flywheel and agitator stop. R1, L1, the turn stick or STOP cancel at any time.
 *
 * SPEED = base + ticks-per-inch x (distance - base distance), kept between MIN_TPS and MAX_TPS:
 * faster when farther than the base distance, slower when closer (v55, drive team 2026-12-03).
 * The three numbers are TeleOp INIT rows (PollenTeleOpTuning), because only the base
 * point has been seen to work: see PollenConfig.CIRCLE_* for where the defaults come from.
 *
 * Pure Java: the TeleOp reads the hardware and passes the numbers in. Every phase change returns
 * one line of text for the recording (kind AIM), like the aim's own AIM_START/AIM_DONE rows.
 */
public final class PollenCircleShot {
    public enum Phase { IDLE, AIMING, SPINNING, FEEDING }

    /** Highest and lowest targets Circle will ever ask for (ticks/s), whatever the distance or
     * settings say. The floor guards against a bad close-up reading: 900 is about 30 in below the
     * base at the default slope, closer than the camera has ever measured the hive (34 in). */
    public static final double MAX_TPS = 1600, MIN_TPS = 900;
    /** Distances beyond this (inches) count as this far: the camera does not see that far reliably. */
    public static final double MAX_DISTANCE_IN = 100;
    /** "Up to speed" for a Circle shot: within this fraction of the target, BOTH ways, because the
     * target can drop (a closer second reading) and an over-fast wheel shoots long. */
    public static final double READY_BAND = .04;
    /** An aim that timed out still shoots if it ended within this many degrees of the target. */
    public static final double SHOOT_IF_WITHIN_DEG = 1.5;

    /** The flywheel target (ticks/s) for a shot from distanceIn (camera distance from the
     * launcher to our cell, inches). Not finite = no distance: base. */
    public static double speedFor(double distanceIn, double base, double baseDistanceIn, double ticksPerIn) {
        if (!Double.isFinite(distanceIn)) return base;
        double d = Math.min(distanceIn, MAX_DISTANCE_IN);
        double speed = base + ticksPerIn * (d - baseDistanceIn);
        return Math.min(Math.max(MAX_TPS, base), Math.max(Math.min(MIN_TPS, base), speed));
    }

    private final double base, baseDistanceIn, ticksPerIn, feedSeconds, spinupSeconds;
    private Phase phase = Phase.IDLE;
    private double target, distanceIn = Double.NaN, startedAt, speedSetAt, feedAt;
    private String distanceSource = "none", feedStartedBy = "", last = "Circle = aim + shoot";
    private int count;

    /** @param feedSeconds 0 = aim only (Circle as before v55: no flywheel, no feed). */
    public PollenCircleShot(double base, double baseDistanceIn, double ticksPerIn, double feedSeconds, double spinupSeconds) {
        this.base = base; this.baseDistanceIn = baseDistanceIn; this.ticksPerIn = ticksPerIn;
        this.feedSeconds = feedSeconds; this.spinupSeconds = spinupSeconds;
    }

    public boolean enabled() { return feedSeconds > 0; }
    public boolean active() { return phase != Phase.IDLE; }
    public boolean feeding() { return phase == Phase.FEEDING; }
    public Phase phase() { return phase; }
    /** What the launcher should be told now, ticks/s (0 when idle). */
    public double launcherTarget() { return active() ? target : 0; }
    public double distanceIn() { return distanceIn; }
    /** Where distanceIn() came from: "camera", "odometry" or "none". */
    public String distanceSource() { return distanceSource; }
    public String lastResult() { return last; }

    /** Circle pressed (also while a shot is running: it starts again, the flywheel keeps going).
     * distanceIn may be NaN (not known yet): the flywheel then heads for the base speed. */
    public String start(double now, double distanceIn, String source) {
        if (!enabled()) return null;
        count++;
        phase = Phase.AIMING; startedAt = now; feedStartedBy = "";
        setDistance(distanceIn, source);
        last = String.format(Locale.US, "SHOT %d: aiming, flywheel to %.0f", count, target);
        return String.format(Locale.US, "SHOT_START n=%d distance_in=%s source=%s target_tps=%.0f base=%.0f base_distance_in=%.1f ticks_per_in=%.1f",
                count, fmt(this.distanceIn), distanceSource, target, base, baseDistanceIn, ticksPerIn);
    }

    /** The aim finished. turnedOk = it settled on the target (or ended close enough). The final
     * distance may be NaN (nothing new): the start's distance stands. */
    public String aimDone(double now, boolean turnedOk, double distanceIn, String source) {
        if (phase != Phase.AIMING) return null;
        if (!turnedOk) return cancel(now, "aim_not_settled");
        if (Double.isFinite(distanceIn)) setDistance(distanceIn, source);
        phase = Phase.SPINNING; speedSetAt = now;
        last = String.format(Locale.US, "SHOT %d: %.0f in (%s), flywheel %.0f", count, this.distanceIn, distanceSource, target);
        return String.format(Locale.US, "SHOT_SPEED n=%d distance_in=%s source=%s target_tps=%.0f after_s=%.2f",
                count, fmt(this.distanceIn), distanceSource, target, now - startedAt);
    }

    /** Every loop. measured = launcher encoder, ticks/s (NaN = no reading). */
    public String tick(double now, double measured) {
        if (phase == Phase.SPINNING) {
            boolean inBand = Double.isFinite(measured) && Math.abs(measured - target) <= READY_BAND * target;
            boolean timer = PollenFeedRule.spinUpTimeIsOver(now - speedSetAt, spinupSeconds);
            if (!inBand && !timer) return null;
            phase = Phase.FEEDING; feedAt = now;
            feedStartedBy = inBand ? "up_to_speed" : "spinup_timer";
            last = String.format(Locale.US, "SHOT %d: FEEDING at %.0f / %.0f", count, measured, target);
            return String.format(Locale.US, "SHOT_FEED n=%d by=%s measured_tps=%s target_tps=%.0f distance_in=%s after_s=%.2f",
                    count, feedStartedBy, fmt(measured), target, fmt(distanceIn), now - startedAt);
        }
        if (phase == Phase.FEEDING && now - feedAt >= feedSeconds) {
            phase = Phase.IDLE;
            last = String.format(Locale.US, "SHOT %d done: %.0f in, %.0f ticks/s", count, distanceIn, target);
            return String.format(Locale.US, "SHOT_DONE n=%d distance_in=%s source=%s target_tps=%.0f feed_by=%s total_s=%.2f",
                    count, fmt(distanceIn), distanceSource, target, feedStartedBy, now - startedAt);
        }
        return null;
    }

    /** Stop everything (driver took over, aim cancelled or refused, STOP). Null if idle. */
    public String cancel(double now, String why) {
        if (!active()) return null;
        Phase was = phase;
        phase = Phase.IDLE;
        last = "SHOT " + count + " CANCELLED: " + why;
        return String.format(Locale.US, "SHOT_CANCEL n=%d reason=%s phase=%s after_s=%.2f", count, why, was, now - startedAt);
    }

    /** One line for the Driver Hub. */
    public String screen() {
        if (!active()) return last;
        return String.format(Locale.US, "%s: %s in (%s), target %.0f ticks/s", phase,
                Double.isFinite(distanceIn) ? String.format(Locale.US, "%.0f", distanceIn) : "?", distanceSource, target);
    }

    private void setDistance(double d, String source) {
        distanceIn = d;
        distanceSource = Double.isFinite(d) ? source : "none";
        target = speedFor(d, base, baseDistanceIn, ticksPerIn);
    }

    private static String fmt(double v) { return Double.isFinite(v) ? String.format(Locale.US, "%.1f", v) : "NaN"; }
}
