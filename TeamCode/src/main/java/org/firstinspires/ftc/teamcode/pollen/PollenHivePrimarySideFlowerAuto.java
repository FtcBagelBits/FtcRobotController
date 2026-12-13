package org.firstinspires.ftc.teamcode.pollen;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Primary Flower Auto", group = "1 Match", preselectTeleOp = "PollenBot")
public final class PollenHivePrimarySideFlowerAuto extends PollenHiveOpMode {
    @Override protected PollenHiveRoute.Plan plan() { return PollenHiveRoute.Plan.PRIMARY; }
}
