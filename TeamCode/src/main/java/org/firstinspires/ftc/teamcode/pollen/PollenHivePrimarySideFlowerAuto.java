package org.firstinspires.ftc.teamcode.pollen;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** MATCH PRIMARY since v79 (2026-12-12; it was Beta Primary - Side Flower).
 * The same shots as Beta Primary - Original Garden, but it drains the flower on our side wall instead of the
 * garden, with the secondary's flower moves, and parks 3 in closer to the side wall (v78). Own saved profile, primary-side-flower. */
@Autonomous(name = "Primary Flower Auto", group = "1 Match", preselectTeleOp = "PollenBot")
public final class PollenHivePrimarySideFlowerAuto extends PollenHiveOpMode {
    @Override protected boolean secondary() { return false; }
    @Override protected boolean angled() { return true; }
    @Override protected PollenHiveRoute.Pickup pickup() { return PollenHiveRoute.Pickup.SIDE_FLOWER; }
}
