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
    // From 36 recorded volleys and 142 recorded brakes, December 11 and 12. See docs/HANDOFF.md.
    static final double DIP_TPS = 50, COAST_TPS_PER_S = 70, BRAKE_TPS_PER_S = 625;
    /** How a ball leaves: degrees above level, and its speed at 1040 ticks/s. Estimates, because the
     * encoder measures the wheel and not the ball. */
    record Release(double angle, double speedAt1040) {}
    /**
     * No single release fits what we know. AUTO's fit reproduces the December 12 speeds from the
     * AUTO spots: 1000 a little soft, 1020 good, 1120 too much. Circle's speed law then falls short.
     * TeleOp keeps the release that makes Circle's law work. Shot practice has to settle which is
     * right. See docs/HANDOFF.md.
     */
    static final Release TELEOP_RELEASE = new Release(FIXED_HOOD_DEG, 212), AUTO_RELEASE = new Release(77, 202);
    Release release = TELEOP_RELEASE;
    /** Turning the stick this far takes the robot back from Circle, as in PollenDriverAim. */
    static final double DRIVER_TURN = .25;

    // The robot's own rules.
    final PollenTeleOpTuning tuning = new PollenTeleOpTuning(null, true);
    final PollenHiveAim aim = new PollenHiveAim();
    final PollenDriverPose pose = new PollenDriverPose();
    final PollenCircleShot circle = tuning.circleShot();
    final PollenManualLauncher manual = new PollenManualLauncher();
    final PollenAgitatorBackOff backOff = tuning.backOff();
    final PollenShotLog marks = new PollenShotLog();
    private final PollenFlywheelBrake brake = new PollenFlywheelBrake();
    final int[] cells;

    // What the mechanisms are doing. down is the drainer, arm its servo position.
    boolean down, feeding;
    double targetTps, measuredTps, roller, arm = tuning.drainerUpPosition();

    // This tick's readings. Like the robot, count a frame's age from when it arrived.
    private double now, frameArrived = Double.NEGATIVE_INFINITY, frameAge;
    private IsHiveReadyForShot.Frame newest, frame;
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
        release = TELEOP_RELEASE;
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
        if (pose.shouldRead(now)) {
            // The field map has +y down and clockwise degrees. The Pinpoint has forward, left, counterclockwise.
            String change = pose.update(now, w.odo.valid() ? "READY" : "LOST",
                    -w.odo.y(), -w.odo.x(), -toRadians(w.odo.h()));
            if (change != null) w.announce(w.odo.valid() ? "Pinpoint back" : "Pinpoint lost");
        }
        if (exposure != null) {
            newest = exposure.tags();
            frameArrived = now;
        }
        frameAge = now - frameArrived;
        frame = frameAge <= PollenHiveAim.MAX_FRAME_AGE_S ? newest : null;
        seen = PollenHiveAim.bearing(frame, Vision.MOUNT, aim.targetLeftIn(), cells);
        if (exposure != null) pose.hive.see(now, pose.x, pose.y, pose.heading, pose.turnRate, seen);
        remembered = pose.hive.fix(now, pose.x, pose.y);
        distance = seen != null ? seen.distanceIn : remembered != null ? remembered.distanceIn : Double.NaN;
        source = seen != null ? "camera" : remembered != null ? "odometry" : "none";
    }

    /** Return the chassis turn: Circle's while it aims, otherwise the driver's. */
    private double aimWithCircle(World w, Input u, int pressed) {
        if ((pressed & AUTO) != 0) startCircle(w);
        boolean driverTurning = abs(u.turn()) > DRIVER_TURN;
        if (driverTurning) cancelShot(w);
        if (!aim.active()) return u.turn();
        if (driverTurning || !Double.isFinite(pose.heading)) {
            aim.cancel(now, pose.heading, "override");
            cancelShot(w);
            return u.turn();
        }
        var output = aim.tick(now, pose.heading, pose.turnRate, frame, frameAge, Vision.MOUNT);
        if (output.active) return output.turn;
        boolean onTarget = "done".equals(aim.finishReason())
                || abs(aim.finishOffDeg()) <= PollenCircleShot.SHOOT_IF_WITHIN_DEG;
        circle.aimDone(now, onTarget, distance, source);
        w.announce(onTarget ? "Circle aligned" : "Aim did not settle");
        return u.turn();
    }

    private void startCircle(World w) {
        aim.cancel(now, pose.heading, "restart");
        if (seen == null && remembered != null) aim.startAnchor(now, pose.heading, remembered.headingRad, "practice");
        else aim.start(now, PollenHiveAim.Source.CAMERA, pose.heading, pose.x, pose.y, false, frame, frameAge, Vision.MOUNT);
        if (aim.active()) {
            circle.start(now, distance, source);
            backOff.start(now);
            w.announce("Circle aim by " + source);
        } else {
            circle.cancel(now, "no_target");
            w.announce(Double.isFinite(pose.heading) ? "Circle needs hive tags" : "Circle needs the Pinpoint");
        }
    }

    private void cancelShot(World w) {
        if (circle.cancel(now, "override") != null) w.announce("Circle cancelled");
    }

    /** R1 or L1 takes the launcher back from Circle. The chassis still finishes Circle's turn. */
    private void runLauncher(World w, Input u) {
        if (u.held(FIRE) || u.held(L1)) cancelShot(w);
        if (circle.active() && !backOff.active(now)) circle.tick(now, measuredTps);
        if (circle.active()) manual.reset();
        else manual.update(now, u.held(FIRE), u.held(L1), down, measuredTps, tuning, backOff);
        targetTps = circle.active() ? circle.launcherTarget() : manual.target;

        boolean feed = circle.feeding() || manual.feeding;
        if (feed && !feeding) {
            marks.start(circle.active() ? "circle" : "r1", distance, source, targetTps, pose.x, pose.y,
                    toDegrees(pose.heading), w.cfg.volts());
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
        return new Brain.Command(turn, 0, release.angle(), exitSpeed(targetTps), feeding, progress, status(u),
                wrap(w.odo.h() + (seen == null ? 0 : seen.degrees)),
                Double.isFinite(distance) ? distance : 0, 0);
    }

    private String status(Input u) {
        if (feeding) return "Feeding";
        if (aim.active()) return "Turning to hive";
        if (targetTps > 0) return "Spinning up";
        if (manual.reversing) return "Launcher reverse";
        if (u.held(L1)) return "Raise drainer";
        if (!Double.isFinite(pose.heading)) return "Pinpoint lost · drive and use R1";
        if (seen != null) return "Camera aim available";
        return remembered != null ? "Stored aim available" : "Find hive tags";
    }

    double exitSpeed(double tps) { return max(0, tps) * release.speedAt1040() / 1040; }

    /** Motor on: approach the target. Off: the heavy wheel coasts until the robot's brake stops it. */
    void spin(double now, double dt) {
        double brakePower = brake.power(now, targetTps, measuredTps);
        if (targetTps != 0) measuredTps += (targetTps - measuredTps) * (1 - exp(-dt / SPIN_TAU));
        else measuredTps = approach(measuredTps, 0, dt * (brakePower < 0 ? BRAKE_TPS_PER_S : COAST_TPS_PER_S));
    }

    /** AUTO sets the same mechanisms. Only a turning launcher sends the agitator's balls out. */
    void runAuto(PollenHiveAuto.Output o) {
        release = AUTO_RELEASE;
        targetTps = o.launcher;
        roller = o.intake;
        feeding = o.agitator > 0 && o.launcher > 0;
        down = o.drainerDown;
        arm = down ? tuning.drainerDownPosition() : tuning.drainerUpPosition();
    }

    Brain.Command autoReport(World w, Input drive) { return report(w, drive, drive.turn()); }

    /** The real decision is a continuous motor command. Ball spacing remains a model input. */
    void feed(World w) {
        if (!feeding || w.jammed || w.load == 0) {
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
