package org.firstinspires.ftc.teamcode.pollen;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** Display the same settings in the same order as the D-pad visits them. */
public final class PollenTeleOpMenu {
    private PollenTeleOpMenu() { }

    public static void show(Telemetry telemetry, PollenTeleOpTuning tuning) {
        for (PollenTeleOpTuning.Row row : tuning.rows()) {
            String marker = row == tuning.selected() ? "> " : "  ";
            switch (row) {
                case LAUNCHER:
                    telemetry.addData(marker + "Launcher ticks/s", "%.0f (default %d)",
                            tuning.launcherVelocity(), PollenConfig.TELEOP_LAUNCHER_TARGET_VELOCITY);
                    break;
                case DRIVE:
                    telemetry.addData(marker + "Drive power", "%.0f%% (default 100%%)",
                            tuning.driveScale() * 100);
                    break;
                case INTAKE_AGITATOR:
                    telemetry.addData(marker + "Agitator power during intake", "%.2f (default %.2f, 0 = off)",
                            tuning.intakeAgitatorPower(), PollenConfig.AGITATOR_INTAKE_POWER);
                    break;
                case DRAIN_AGITATOR:
                    telemetry.addData(marker + "Agitator on while draining", "%s (default ON, no R2 needed; LEFT = off)",
                            tuning.drainAgitator() ? "ON" : "OFF");
                    break;
                case DRAIN_REVERSE:
                    telemetry.addData(marker + "L2 reverses roller while draining", "%s (default ON; LEFT = off)",
                            tuning.drainReverse() ? "ON" : "OFF");
                    break;
                case AIM_LEFT:
                    telemetry.addData(marker + "Circle aim target in left of center", "%.1f (default %.1f; - = right)",
                            tuning.aimTargetLeftIn(), PollenConfig.AIM_TARGET_LEFT_IN);
                    break;
                case CIRCLE_FEED:
                    telemetry.addData(marker + "Circle feed s (0 = aim only)", "%.1f (default %.1f)",
                            tuning.circleFeedSeconds(), PollenConfig.CIRCLE_FEED_SECONDS);
                    break;
                case CIRCLE_BASE:
                    telemetry.addData(marker + "Circle base ticks/s", "%.0f (default %.0f)",
                            tuning.circleBaseVelocity(), PollenConfig.CIRCLE_BASE_TPS);
                    break;
                case CIRCLE_SLOPE:
                    telemetry.addData(marker + "Circle ticks/s per in farther", "%.0f (default %.0f)",
                            tuning.circleTicksPerInch(), PollenConfig.CIRCLE_TICKS_PER_IN);
                    break;
                case CIRCLE_DISTANCE:
                    telemetry.addData(marker + "Circle base distance in", "%.0f (default %.0f)",
                            tuning.circleBaseDistanceIn(), PollenConfig.CIRCLE_BASE_DISTANCE_IN);
                    break;
                case LIGHT_NEAR:
                    telemetry.addData(marker + "Light green from in", "%.0f (default %.0f)",
                            tuning.lightNearIn(), PollenShotLight.DEFAULT_NEAR_IN);
                    break;
                case LIGHT_FAR:
                    telemetry.addData(marker + "Light green to in", "%.0f (default %.0f)",
                            tuning.lightFarIn(), PollenShotLight.DEFAULT_FAR_IN);
                    break;
                case SPINUP:
                    telemetry.addData(marker + "Spin-up before feed", "%.1f s (default %.1f s)",
                            tuning.spinupSeconds(), PollenConfig.LAUNCHER_SPINUP_SECONDS);
                    break;
                case AGITATOR:
                    telemetry.addData(marker + "Agitator power while feeding", "%.2f (default %.2f)",
                            tuning.agitatorPower(), PollenConfig.AGITATOR_FEED_POWER);
                    break;
                case DRAINER_UP:
                    telemetry.addData(marker + "Drainer up position", "%.2f (+/- 0.01)", tuning.drainerUpPosition());
                    break;
                case DRAINER_DOWN:
                    telemetry.addData(marker + "Drainer down position", "%.2f (+/- 0.01)", tuning.drainerDownPosition());
                    break;
                case DRAINER_STEP:
                    telemetry.addData(marker + "Drainer step", "%.3f (+/- 0.002)", tuning.drainerStep());
                    break;
                case BACKOFF:
                    telemetry.addData(marker + "Agitator back-off at spin-up", "%.2f s (default 0 = off)",
                            tuning.backOffSeconds());
                    break;
                case LAUNCHER_P:
                    telemetry.addData(marker + "Launcher P", "%.0f (default %.0f)",
                            tuning.launcherP(), PollenLauncherPidf.P);
                    break;
                case LAUNCHER_F:
                    telemetry.addData(marker + "Launcher F", "%.1f (default %.1f)",
                            tuning.launcherF(), PollenLauncherPidf.F);
                    break;
                case F_COMP:
                    telemetry.addData(marker + "Launcher F follows battery", "%s (default OFF; RIGHT = on)",
                            tuning.fBatteryComp() ? "ON" : "OFF");
                    break;
                case DRAINER_CLEAR:
                    telemetry.addData(marker + "Shot clearance", "%.0f%%", tuning.arm().percent());
                    break;
            }
        }
        telemetry.addData("Controls", "D-pad UP/DOWN selects; LEFT/RIGHT edits; Triangle = defaults");
        telemetry.addData("Settings", tuning.isDefault() ? "DEFAULTS" : "CHANGED - check before START");
    }
}
