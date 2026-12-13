package org.firstinspires.ftc.teamcode.pollen;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** MATCH SECONDARY since v55 (it was Beta Secondary Shooter - Angled; the team ran it in meet 2).
 * Secondary Shooter + Flower, shot from an angle (v41). From the secondary start it drives one
 * straight leg to a spot off the wall and to the right (toward the flower side) with the flywheel
 * spinning up, turns to aim at our cell (PollenFieldGeometry.aimDegrees, allowing for the cell's
 * middle being 2.7 in right of the start), waits for our cell UP (the partner's tip), shoots,
 * drains the flower, comes back to the same spot, turns, shoots again without a camera wait, and
 * parks in the outer slot. Otherwise the same as Secondary Shooter + Flower. Own saved profile
 * (secondary-angled). */
@Autonomous(name = "Secondary Shooter - Angled", group = "1 Match", preselectTeleOp = "PollenBot")
public final class PollenHiveSecondaryAngledAuto extends PollenHiveOpMode {
    @Override protected boolean secondary() { return true; }
    @Override protected boolean angled() { return true; }
}
