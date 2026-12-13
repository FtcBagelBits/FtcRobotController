package org.firstinspires.ftc.teamcode.pollen;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Calibration Primary Shot Only", group = "4 Calibration")
public final class PollenHiveShotPractice extends PollenHiveOpMode {
    @Override protected PollenHiveRoute.Plan plan() { return PollenHiveRoute.Plan.PRIMARY; }
    @Override protected PollenHiveAuto.Run run() { return PollenHiveAuto.Run.SHOT_ONLY; }
}
