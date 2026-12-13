package org.firstinspires.ftc.teamcode.pollen;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Secondary Shooter - Angled", group = "1 Match", preselectTeleOp = "PollenBot")
public final class PollenHiveSecondaryAngledAuto extends PollenHiveOpMode {
    @Override protected PollenHiveRoute.Plan plan() { return PollenHiveRoute.Plan.SECONDARY; }
}
