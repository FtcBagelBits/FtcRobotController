package org.firstinspires.ftc.teamcode.pollen;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Primary Shooter - Angled Left with one change: it drains the flower on our side wall instead of the
 * garden, with the secondary's flower moves. Own saved profile, primary-side-flower. */
@Autonomous(name = "Beta Primary - Side Flower", group = "2 Beta Test", preselectTeleOp = "PollenBot")
public final class PollenHivePrimarySideFlowerAuto extends PollenHiveOpMode {
    @Override protected boolean secondary() { return false; }
    @Override protected boolean angled() { return true; }
    @Override protected PollenHiveRoute.Pickup pickup() { return PollenHiveRoute.Pickup.SIDE_FLOWER; }
}
