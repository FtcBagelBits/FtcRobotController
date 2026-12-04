package org.firstinspires.ftc.teamcode.pollen;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
/** EMERGENCY since v55: the straight wall shot. The match mode is now Primary Shooter - Angled Left
 * (the team ran the angled modes in meet 2). Kept for a field where the angled spot will not work. */
@Autonomous(name = "Emergency Primary Shooter + Garden", group = "3 Emergency", preselectTeleOp = "PollenBot")
public final class PollenHivePrimaryAuto extends PollenHiveOpMode {
    @Override protected boolean secondary() { return false; }
}
