package org.firstinspires.ftc.teamcode.pollen;

/**
 * The launcher's velocity PIDF gains, in ONE place, and an optional battery correction for F.
 *
 * The launcher runs in RUN_USING_ENCODER: the hub holds a target speed by itself. Roughly, the
 * power it sends is F x target (enough to hold that speed) plus P x the speed error (to catch
 * up after a ball slows the wheel). Every OpMode that spins the launcher (PollenBot TeleOp,
 * Calibration Launcher, the hive autos, the Odo shooters) used to type its own;
 * now they all read P, I, D and F here. TeleOp, Calibration Launcher (PollenTeleOpTuning)
 * and the hive autos (PollenHiveSettings.LAUNCHER_GAINS, v70) can change P and F in INIT.
 *
 * BATTERY CORRECTION (TeleOp INIT row, off by default, untested on the robot): the same power
 * turns the wheel slower on a tired battery, so F is multiplied by NOMINAL_VOLTS / battery volts.
 * The run history shows the battery at about 10 V while feeding (12.4-12.7 V at START) and the
 * wheel dropping to 81-92% of its target per volley (docs/research/cycle-time.md). Outside
 * MIN_VOLTS..MAX_VOLTS the reading is treated as wrong and F is left alone.
 *
 * Pure Java: the OpMode sends the numbers to the motor (setPIDFCoefficients) when send() says so.
 */
public final class PollenLauncherPidf {
    /** The gains every launcher OpMode has used since the goBILDA StarterBot (team-measured
     * spin-up and speeds were all taken with these) were P 40, F 12.5. v70: P 150, F 14.5. On
     * 2026-12-11 the weighted wheel sat 5 % below its target and needed 1-1.6 s to recover from a
     * ball, with the next ball 0.4 s later, so balls 2-4 left about 3 % slower. The new numbers come
     * from a model fitted to those recordings. Treat a change as new measured data. */
    public static final double P = 150, I = 0, D = 0, F = 14.5;
    /** F is right as it is at this battery voltage (a fresh battery reads 12.4-12.7 V at START). */
    public static final double NOMINAL_VOLTS = 12.5;
    /** Readings outside this range are not believed: no correction. */
    public static final double MIN_VOLTS = 9, MAX_VOLTS = 14;
    /** The correction never moves F by more than this factor either way. */
    public static final double MAX_SCALE = 1.35;
    /** Tell the hub again only when F has moved this much (each send is a message to the hub). */
    public static final double RESEND_FRACTION = .02;
    /** ... and not more often than this, seconds. */
    public static final double MIN_RESEND_SECONDS = 1.0;

    /** F for this battery reading. volts NaN or out of range: f unchanged. */
    public static double compensatedF(double f, double volts) {
        if (!Double.isFinite(volts) || volts < MIN_VOLTS || volts > MAX_VOLTS) return f;
        double scale = Math.max(1 / MAX_SCALE, Math.min(MAX_SCALE, NOMINAL_VOLTS / volts));
        return f * scale;
    }

    private final double p, f;
    private final boolean compensate;
    private double sentF = Double.NaN, sentAt = Double.NEGATIVE_INFINITY;

    /** @param compensate true = scale F with the battery (TeleOp INIT row). */
    public PollenLauncherPidf(double p, double f, boolean compensate) {
        this.p = p; this.f = f; this.compensate = compensate;
    }

    public double p() { return p; }
    /** F to use with this battery reading (the plain F when the correction is off). */
    public double f(double volts) { return compensate ? compensatedF(f, volts) : f; }
    public boolean compensating() { return compensate; }

    /**
     * Every loop. Returns the F to send to the hub now, or NaN when nothing needs sending.
     * The first call always sends; later calls send only when the corrected F moved by
     * RESEND_FRACTION and MIN_RESEND_SECONDS have passed.
     */
    public double send(double now, double volts) {
        double want = f(volts);
        boolean first = Double.isNaN(sentF);
        if (!first && (Math.abs(want - sentF) < RESEND_FRACTION * sentF || now - sentAt < MIN_RESEND_SECONDS))
            return Double.NaN;
        sentF = want; sentAt = now;
        return want;
    }

    /** The F last sent (NaN before the first send). */
    public double sentF() { return sentF; }

    /** One line for the recording's START settings and the robot log. */
    public String describe() {
        return String.format(java.util.Locale.US, "pidf_p=%.1f pidf_i=%.1f pidf_d=%.1f pidf_f=%.2f f_battery_comp=%s",
                p, I, D, f, compensate ? "on" : "off");
    }
}
