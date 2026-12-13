package org.firstinspires.ftc.teamcode.pollen;

/** One pair of servo endpoints for all modes. Clearance is a fraction of that travel. */
public final class PollenDrainer {
    public static final String PROFILE = "drainer";
    public static final double UP = .45, DOWN = .02, CLEAR_PERCENT = 20;
    public final PollenHiveSettings.Values values =
            new PollenHiveSettings.Values(
                    new PollenHiveSettings.Row[] {
                        new PollenHiveSettings.Row("up", "Up", UP, UP, .01, 0, 1),
                        new PollenHiveSettings.Row("down", "Down", DOWN, DOWN, .01, 0, 1),
                        new PollenHiveSettings.Row(
                                "clearPct",
                                "Shot clearance %",
                                CLEAR_PERCENT,
                                CLEAR_PERCENT,
                                1,
                                0,
                                100)
                    },
                    false);

    public double up() {
        return values.get("up");
    }

    public double down() {
        return values.get("down");
    }

    public double percent() {
        return values.get("clearPct");
    }

    public double clear() {
        return up() + (down() - up()) * percent() / 100;
    }

    /** Leave an already lowered arm where it is. */
    public double position(double requested, boolean shooting) {
        if (!shooting) return requested;
        return down() < up() ? Math.min(requested, clear()) : Math.max(requested, clear());
    }

    public String toString() {
        return String.format(
                java.util.Locale.US,
                "up %.3f, clear %.3f (%.0f%%), down %.3f%s",
                up(),
                clear(),
                percent(),
                down(),
                values.changedCount() == 0 ? "" : " CHANGED");
    }
}
