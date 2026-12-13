package org.firstinspires.ftc.teamcode.pollen;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Calibration Secondary Shot Only", group = "4 Calibration")
public final class PollenHiveSecondaryShotPractice extends PollenHiveOpMode {
    @Override protected PollenHiveRoute.Plan plan() { return PollenHiveRoute.Plan.SECONDARY; }
    @Override protected PollenHiveAuto.Run run() { return PollenHiveAuto.Run.SHOT_ONLY; }
}
