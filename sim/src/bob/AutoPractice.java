package bob;

import org.firstinspires.ftc.teamcode.pollen.*;
import static bob.Setup.*;
import static java.lang.Math.*;

/**
 * The 30 second AUTO. PollenHiveAuto is the robot's own match controller, with its default INIT
 * rows. This class only hands it the simulated sensors and passes its commands to Bob.
 */
final class AutoPractice {
    private final PollenHiveAuto auto;
    private final double startX, startY, startHeading;
    private IsHiveReadyForShot.Frame newest;
    PollenHiveAuto.Output now;
    /** The robot's own name for the current step, such as "FLOWER: Left 1". */
    String phase = "";

    AutoPractice(Setup cfg) {
        boolean secondary = cfg.start() == SECONDARY;
        var route = new PollenHiveRoute(secondary ? PollenHiveRoute.Plan.SECONDARY : PollenHiveRoute.Plan.PRIMARY);
        route.selectMatchAlliance(cfg.side() < 0);
        int cell = IsHiveReadyForShot.allowedCells(secondary, cfg.alliance())[0];
        auto = new PollenHiveAuto(route, new IsHiveReadyForShot(Vision.MOUNT, cell));
        auto.start(0);
        startX = cfg.startX();
        startY = cfg.startY();
        startHeading = cfg.startHeading();
    }

    /** One loop of PollenHiveOpMode. Returns the drive command as if a driver had made it. */
    Input step(World w, Input u, Vision.Exposure frame) {
        // The robot zeroes its Pinpoint at START: forward and left inches, counterclockwise radians.
        double dx = w.odo.x() - startX, dy = w.odo.y() - startY;
        double forward = dx * sn(startHeading) - dy * cs(startHeading);
        double left = -(dx * cs(startHeading) + dy * sn(startHeading));
        double heading = -toRadians(wrap(w.odo.h() - startHeading));
        // The Limelight keeps answering with its newest frame until the next one arrives.
        if (frame != null) newest = frame.tags();
        now = auto.tick(w.tick * DT, newest,
                forward, left, heading, w.robot.measuredTps, w.odo.valid());
        if (!now.phase.equals(phase)) {
            phase = now.phase;
            w.announce(phase);
        }
        w.robot.runAuto(now);
        return new Input(now.forward, now.strafe, clamp(now.turn, -1, 1), u.keys(), 0);
    }
}
