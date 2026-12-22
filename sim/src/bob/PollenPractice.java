package bob;

import org.firstinspires.ftc.teamcode.pollen.*;
import static bob.Input.*;
import static bob.Setup.*;
import static java.lang.Math.*;

/**
 * Profile R: PollenBot's own aiming, shooting and drainer rules, without its motors.
 * step() follows the order of PollenBot.loop(). The classes named Pollen... are the robot's code.
 */
final class PollenPractice {
    // Median of 50 December 12 spin-ups in the training set. First-order approximation.
    static final double SPIN_96_SECONDS = 1.103;
    static final double SPIN_TAU = -SPIN_96_SECONDS / log(.04);
    // Estimates only. The encoder measures wheel speed, not the speed of a departing ball.
    static final double EXIT_IN_S_AT_1040 = 212;
    /** Turning the stick this far takes the robot back from Circle, as in PollenDriverAim. */
    static final double DRIVER_TURN = .25;

    // The robot's own rules.
    final PollenTeleOpTuning tuning = new PollenTeleOpTuning(null, true);
    final PollenHiveAim aim = new PollenHiveAim();
    final PollenHiveAnchor anchor = new PollenHiveAnchor();
    final PollenCircleShot circle = tuning.circleShot();
    final PollenManualLauncher manual = new PollenManualLauncher();
    final PollenAgitatorBackOff backOff = tuning.backOff();
    final PollenShotLog marks = new PollenShotLog();
    final int[] cells;

    // What the mechanisms are doing. down is the drainer, arm its servo position.
    boolean down, feeding;
    double targetTps, measuredTps, roller, arm = tuning.drainerUpPosition();

    // This tick's readings, in TeamCode's directions: forward, left, counterclockwise radians.
    private double now, x, y, heading, turnRate;
    private boolean poseKnown;
    private Vision.Exposure latest;
    private double frameAge;
    private IsHiveReadyForShot.Frame frame;
    private PollenHiveAim.Bearing seen;
    private PollenHiveAnchor.Fix remembered;
    private double distance;
    private String source;

    private int heldBefore;
    private double feedAt;

    PollenPractice(Setup cfg) {
        cells = new int[]{cfg.first(), cfg.second()};
        aim.setCells(cells);
    }

    Brain.Command step(World w, Input u, Vision.Exposure exposure) {
        int pressed = u.keys() & ~heldBefore;
        heldBefore = u.keys();
        moveDrainer(pressed);
        readSensors(w, exposure);
        double turn = aimWithCircle(w, u, pressed);
        runLauncher(w, u);
        if (marks.buttons(u.held(MORE), u.held(FEWER)) != null) w.announce("Driver marked " + marks.scored());
        runRollers(u);
        if (manual.reversing && w.jammed) {
            w.jammed = false;
            w.announce("Jam cleared");
        }
        return report(w, u, turn);
    }

    /** Cross toggles, Square raises, D-pad up and down nudge. */
    private void moveDrainer(int pressed) {
        if ((pressed & NUDGE_UP) != 0) arm += tuning.drainerStep();
        if ((pressed & NUDGE_DOWN) != 0) arm -= tuning.drainerStep();
        if ((pressed & CROSS) != 0) {
            down = !down;
            arm = down ? tuning.drainerDownPosition() : tuning.drainerUpPosition();
        }
        if ((pressed & SQUARE) != 0) {
            down = false;
            arm = tuning.drainerUpPosition();
        }
        arm = clamp(arm, 0, 1);
        down = tuning.drainerIsDown(arm, down);
    }

    /** Prefer a fresh view of our cell. Use the remembered cell if the tags disappear. */
    private void readSensors(World w, Vision.Exposure exposure) {
        now = w.tick * DT;
        x = -w.odo.y();
        y = -w.odo.x();
        heading = -toRadians(w.odo.h());
        turnRate = -toRadians(w.odo.omega());
        poseKnown = w.odo.valid();
        if (!poseKnown) {
            anchor.forget();
            latest = null;
        } else if (exposure != null && exposure.pose().valid()) latest = exposure;

        frameAge = latest == null ? Double.POSITIVE_INFINITY : (w.tick - latest.tick()) * DT;
        frame = frameAge <= PollenHiveAim.MAX_FRAME_AGE_S ? latest.tags() : null;
        seen = PollenHiveAim.bearing(frame, Vision.MOUNT, aim.targetLeftIn(), cells);
        if (poseKnown && exposure != null && exposure == latest) anchor.see(now, x, y, heading, turnRate, seen);
        remembered = anchor.fix(now, x, y);
        distance = seen != null ? seen.distanceIn : remembered != null ? remembered.distanceIn : Double.NaN;
        source = seen != null ? "camera" : remembered != null ? "odometry" : "none";
    }

    /** Return the chassis turn: Circle's while it aims, otherwise the driver's. */
    private double aimWithCircle(World w, Input u, int pressed) {
        if (!poseKnown || abs(u.turn()) > DRIVER_TURN || u.held(L1) || u.held(FIRE)) {
            aim.cancel(now, heading, "override");
            if (circle.cancel(now, "override") != null) w.announce("Circle cancelled");
        } else if ((pressed & AUTO) != 0) startCircle(w);

        if (!aim.active()) return u.turn();
        var output = aim.tick(now, heading, turnRate, frame, frameAge, Vision.MOUNT);
        if (output.active) return output.turn;
        boolean onTarget = "done".equals(aim.finishReason())
                || abs(aim.finishOffDeg()) <= PollenCircleShot.SHOOT_IF_WITHIN_DEG;
        circle.aimDone(now, onTarget, distance, source);
        w.announce(onTarget ? "Circle aligned" : "Aim did not settle");
        return u.turn();
    }

    private void startCircle(World w) {
        aim.cancel(now, heading, "restart");
        if (seen == null && remembered != null) aim.startAnchor(now, heading, remembered.headingRad, "practice");
        else aim.start(now, PollenHiveAim.Source.CAMERA, heading, x, y, false, frame, frameAge, Vision.MOUNT);
        if (aim.active()) {
            circle.start(now, distance, source);
            backOff.start(now);
            w.announce("Circle aim by " + source);
        } else {
            circle.cancel(now, "no_target");
            w.announce("Circle needs hive tags");
        }
    }

    /** Circle's shot or R1 and L1 set the wheel speed and decide when to feed. */
    private void runLauncher(World w, Input u) {
        if (circle.active() && !backOff.active(now)) circle.tick(now, measuredTps);
        if (circle.active()) manual.reset();
        else manual.update(now, u.held(FIRE), u.held(L1), down, measuredTps, tuning, backOff);
        targetTps = circle.active() ? circle.launcherTarget() : manual.target;

        boolean feed = circle.feeding() || manual.feeding;
        if (feed && !feeding) {
            marks.start(circle.active() ? "circle" : "r1", distance, source, targetTps, x, y,
                    toDegrees(heading), w.cfg.volts());
            feedAt = now;
            w.announce(circle.active() ? "Circle feed" : "R1 feed");
        } else if (!feed && feeding) {
            marks.end(now - feedAt, -1, Double.NaN);
            w.announce("Feed stopped");
        }
        feeding = feed;
    }

    private void runRollers(Input u) {
        double trigger = PollenTeleOpTuning.triggerPower(max(0, u.trigger()), max(0, -u.trigger()), u.held(L1));
        roller = tuning.intakePower(trigger, down, feeding, PollenConfig.INTAKE_FEED_BOOST);
    }

    private Brain.Command report(World w, Input u, double turn) {
        int progress = targetTps <= 0 ? 0 : (int) clamp(round(100 * measuredTps / targetTps), 0, 100);
        return new Brain.Command(turn, 0, FIXED_HOOD_DEG, exitSpeed(targetTps), feeding, progress, status(u),
                wrap(w.odo.h() + (seen == null ? 0 : seen.degrees)),
                Double.isFinite(distance) ? distance : 0, 0);
    }

    private String status(Input u) {
        if (!poseKnown) return "Odometry lost";
        if (feeding) return "Feeding";
        if (aim.active()) return "Turning to hive";
        if (targetTps > 0) return "Spinning up";
        if (manual.reversing) return "Launcher reverse";
        if (u.held(L1)) return "Raise drainer";
        if (seen != null) return "Camera aim available";
        return remembered != null ? "Stored aim available" : "Find hive tags";
    }

    static double exitSpeed(double tps) { return max(0, tps) * EXIT_IN_S_AT_1040 / 1040; }

    void spin(double dt) { measuredTps += (targetTps - measuredTps) * (1 - exp(-dt / SPIN_TAU)); }

    /** The real decision is a continuous motor command. Ball spacing remains a model input. */
    void feed(World w) {
        if (!feeding || w.jammed || !w.odo.valid() || w.load == 0) {
            w.pending = 0;
            w.cooldown = 0;
            return;
        }
        if (w.pending == 0) {
            w.automatic = circle.feeding();
            w.feedStart = w.tick;
            w.pending = w.cooldown > 0 ? w.cooldown : w.cfg.feedTicks();
            w.cooldown = 0;
        }
    }
}
