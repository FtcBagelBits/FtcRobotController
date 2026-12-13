package org.firstinspires.ftc.teamcode.pollen;

/** Shared R1 and L1 decisions for PollenBot and Calibration Launcher. No hardware calls. */
public final class PollenManualLauncher {
    public boolean launching, reversing, feeding;
    public double target, feedStartedAt;
    public String feedStartedBy = "";
    private double pressedAt;

    public void reset() {
        launching = reversing = feeding = false;
        target = 0;
    }

    public void update(
            double now,
            boolean r1,
            boolean l1,
            boolean drainerDown,
            double measured,
            PollenTeleOpTuning tuning,
            PollenAgitatorBackOff backOff) {
        // L1 always cancels feeding. Reverse only when the drainer is up.
        if (l1 || !r1) {
            reset();
            backOff.cancel();
            reversing = l1 && !drainerDown;
            if (reversing) target = -PollenConfig.LAUNCHER_REVERSE_VELOCITY;
            return;
        }

        if (!launching) {
            pressedAt = now;
            backOff.start(now);
            launching = true;
        }
        target = tuning.launcherVelocity();
        // Keep feeding through speed dips until the driver releases the button.
        if (feeding || backOff.active(now)) return;
        boolean ready = tuning.launcherIsUpToSpeed(measured);
        if (ready || tuning.spinUpTimeIsOver(now - pressedAt)) {
            feeding = true;
            feedStartedAt = now - pressedAt;
            feedStartedBy = ready ? "up to speed" : "spin-up timer";
        }
    }
}
