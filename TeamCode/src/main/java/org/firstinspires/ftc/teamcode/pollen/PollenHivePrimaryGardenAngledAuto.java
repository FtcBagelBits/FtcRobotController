package org.firstinspires.ftc.teamcode.pollen;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Beta Primary - Original Garden with one change: it goes into the garden turned about 11 degrees, so
 * the frame corner next to the side wall no longer reaches the balls first (PollenCollectionSequence
 * ANGLED_GARDEN). Own saved profile, primary-garden-angled. */
@Autonomous(name = "Beta Primary - Angled Garden", group = "2 Beta Test", preselectTeleOp = "PollenBot")
public final class PollenHivePrimaryGardenAngledAuto extends PollenHiveOpMode {
    @Override protected boolean secondary() { return false; }
    @Override protected boolean angled() { return true; }
    @Override protected PollenHiveRoute.Pickup pickup() { return PollenHiveRoute.Pickup.ANGLED_GARDEN; }
}
