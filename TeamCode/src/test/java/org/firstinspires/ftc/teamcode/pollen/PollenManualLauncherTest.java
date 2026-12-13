package org.firstinspires.ftc.teamcode.pollen;

public final class PollenManualLauncherTest {
    private static void check(boolean ok, String why) {
        if (!ok) throw new AssertionError(why);
    }

    public static void main(String[] args) {
        PollenManualLauncher controls = new PollenManualLauncher();
        PollenTeleOpTuning tuning = new PollenTeleOpTuning(1040, 3, 1, null, true);
        PollenAgitatorBackOff backOff = new PollenAgitatorBackOff(.2);
        controls.update(0, true, false, false, 1040, tuning, backOff);
        check(controls.launching && !controls.feeding, "Wait for back-off");
        controls.update(.25, true, false, false, 1040, tuning, backOff);
        check(controls.feeding && controls.target == 1040, "R1 feeds at speed");
        controls.update(.5, true, false, false, 900, tuning, backOff);
        check(controls.feeding, "Keep feeding through a dip");
        controls.update(1, true, true, false, 900, tuning, backOff);
        check(controls.reversing && !controls.feeding && controls.target < 0, "L1 wins");
        controls.update(1.1, true, true, true, 0, tuning, backOff);
        check(!controls.reversing && controls.target == 0, "Drainer down blocks reverse");
        controls.update(2, true, false, false, 900, tuning, backOff);
        controls.update(4.9, true, false, false, 900, tuning, backOff);
        check(!controls.feeding && !controls.reversing, "A fresh press needs a new spin-up");
        controls.update(5, true, false, false, 900, tuning, backOff);
        check(controls.feeding && controls.feedStartedAt == 3, "Spin-up fallback");
        controls.update(6, false, false, false, 1040, tuning, backOff);
        check(!controls.feeding && controls.target == 0, "Release stops");
        System.out.println("PASS shared TeleOp launcher controls");
    }
}
