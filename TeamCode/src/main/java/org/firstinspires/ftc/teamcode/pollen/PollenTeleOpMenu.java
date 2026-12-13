package org.firstinspires.ftc.teamcode.pollen;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** Display the same settings in the same order as the D-pad visits them. */
public final class PollenTeleOpMenu {
    private PollenTeleOpMenu() { }

    public static void show(Telemetry telemetry, PollenTeleOpTuning tuning) {
        for (PollenTeleOpTuning.Row row : tuning.rows()) {
            String marker = row == tuning.selected() ? "> " : "  ";
            telemetry.addData(marker + row.label, tuning.display(row));
        }
        telemetry.addData("Controls", "Up/down selects, left/right edits, triangle restores defaults");
        telemetry.addData("Settings", tuning.isDefault() ? "DEFAULTS" : "CHANGED - check before START");
    }
}
