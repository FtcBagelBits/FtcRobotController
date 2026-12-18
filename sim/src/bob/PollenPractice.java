package bob;

import org.firstinspires.ftc.teamcode.pollen.*;
import static bob.Input.*;
import static bob.Setup.*;
import static java.lang.Math.*;

/** Desktop adapter for the hardware-free decisions in PollenBot. No SDK or motor calls. */
final class PollenPractice {
    // Median of 50 December 12 spin-ups in the training set. First-order approximation.
    static final double SPIN_96_SECONDS = 1.103;
    static final double SPIN_TAU = -SPIN_96_SECONDS / log(.04);
    // Estimates only. The encoder measures wheel speed, not the speed of a departing ball.
    static final double EXIT_IN_S_AT_1040 = 212;
    final PollenTeleOpTuning tuning = new PollenTeleOpTuning(null,true);
    final PollenHiveAim aim = new PollenHiveAim();
    final PollenHiveAnchor anchor = new PollenHiveAnchor();
    final PollenCircleShot circle = tuning.circleShot();
    final PollenManualLauncher manual = new PollenManualLauncher();
    final PollenAgitatorBackOff backOff = tuning.backOff();
    final PollenShotLog marks = new PollenShotLog();
    final int[] cells;
    Vision.Exposure latest;
    boolean down, feeding;
    double targetTps, measuredTps, roller, arm = tuning.drainerUpPosition();
    private int previous;
    private double feedAt;

    PollenPractice(Setup cfg){
        cells = new int[]{cfg.first(), cfg.second()};
        aim.setCells(cells);
    }

    private void drainer(int pressed){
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
        arm = clamp(arm,0,1);
        down = tuning.drainerIsDown(arm,down);
    }

    Brain.Command step(World w,Input u,Vision.Exposure exposure){
        int pressed = u.keys() & ~previous;
        previous = u.keys();
        drainer(pressed);
        double now = w.tick * DT;
        // Canvas +y is down and heading is clockwise. TeamCode uses forward, left, CCW.
        var p = w.odo;
        double x = -p.y(), y = -p.x(), h = -toRadians(p.h()), rate = -toRadians(p.omega());
        if (!p.valid()) {
            anchor.forget();
            latest = null;
        } else if (exposure != null && exposure.pose().valid()) {
            latest = exposure;
        }
        double age = latest == null ? Double.POSITIVE_INFINITY : (w.tick-latest.tick())*DT;
        var frame = age <= PollenHiveAim.MAX_FRAME_AGE_S ? latest.tags() : null;
        var bearing = PollenHiveAim.bearing(frame,Vision.MOUNT,aim.targetLeftIn(),cells);
        if (p.valid() && exposure != null && exposure == latest) anchor.see(now,x,y,h,rate,bearing);
        var fix = anchor.fix(now,x,y);
        double distance = bearing != null ? bearing.distanceIn : fix != null ? fix.distanceIn : Double.NaN;
        String source = bearing != null ? "camera" : fix != null ? "odometry" : "none";
        boolean r1 = u.held(FIRE), l1 = u.held(L1);
        if (!p.valid() || abs(u.turn()) > .25 || l1 || r1) {
            aim.cancel(now,h,"override");
            if (circle.cancel(now,"override") != null) w.announce("Circle cancelled");
        } else if ((pressed & AUTO) != 0) {
            aim.cancel(now,h,"restart");
            if (bearing == null && fix != null) aim.startAnchor(now,h,fix.headingRad,"practice");
            else aim.start(now,PollenHiveAim.Source.CAMERA,h,x,y,false,frame,age,Vision.MOUNT);
            if (aim.active()) {
                circle.start(now,distance,source);
                backOff.start(now);
                w.announce("Circle aim by "+source);
            } else {
                circle.cancel(now,"no_target");
                w.announce("Circle needs hive tags");
            }
        }
        double turn = u.turn();
        if (aim.active()) {
            var output = aim.tick(now,h,rate,frame,age,Vision.MOUNT);
            if (output.active) turn = output.turn;
            else {
                boolean onTarget = "done".equals(aim.finishReason())
                        || abs(aim.finishOffDeg()) <= PollenCircleShot.SHOOT_IF_WITHIN_DEG;
                circle.aimDone(now,onTarget,distance,source);
                w.announce(onTarget ? "Circle aligned" : "Aim did not settle");
            }
        }
        if (circle.active() && !backOff.active(now)) circle.tick(now,measuredTps);
        if (circle.active()) manual.reset();
        else manual.update(now,r1,l1,down,measuredTps,tuning,backOff);
        targetTps = circle.active() ? circle.launcherTarget() : manual.target;
        boolean send = circle.feeding() || manual.feeding;
        if (send && !feeding) {
            marks.start(circle.active()?"circle":"r1",distance,source,targetTps,x,y,toDegrees(h),w.cfg.volts());
            feedAt = now;
            w.announce(circle.active()?"Circle feed":"R1 feed");
        } else if (!send && feeding) {
            marks.end(now-feedAt,-1,Double.NaN);
            w.announce("Feed stopped");
        }
        feeding = send;
        if (marks.buttons(u.held(MORE),u.held(FEWER)) != null) w.announce("Driver marked "+marks.scored());
        double trigger = PollenTeleOpTuning.triggerPower(max(0,u.trigger()),max(0,-u.trigger()),l1);
        roller = tuning.intakePower(trigger,down,feeding,PollenConfig.INTAKE_FEED_BOOST);
        if (manual.reversing && w.jammed) {
            w.jammed=false;
            w.announce("Jam cleared");
        }
        String why = !p.valid()?"Odometry lost":feeding?"Feeding":aim.active()?"Turning to hive":
                targetTps>0?"Spinning up":manual.reversing?"Launcher reverse":l1?"Raise drainer":
                bearing!=null?"Camera aim available":fix!=null?"Stored aim available":"Find hive tags";
        int progress = targetTps<=0?0:(int)clamp(round(100*measuredTps/targetTps),0,100);
        return new Brain.Command(turn,0,69,exitSpeed(targetTps),send,progress,why,
                wrap(p.h()+(bearing==null?0:bearing.degrees)),Double.isFinite(distance)?distance:0,0);
    }

    static double exitSpeed(double tps){
        return max(0,tps)*EXIT_IN_S_AT_1040/1040;
    }

    void spin(double dt){
        measuredTps += (targetTps-measuredTps)*(1-exp(-dt/SPIN_TAU));
    }

    // The real decision is a continuous motor command. Ball spacing remains a model input.
    void feed(World w){
        if (!feeding || w.jammed || !w.odo.valid() || w.load==0) {
            w.pending=0;
            w.cooldown=0;
            return;
        }
        if (w.pending==0) {
            w.automatic=circle.feeding();
            w.feedStart=w.tick;
            w.pending=w.cooldown>0 ? w.cooldown : w.cfg.feedTicks();
            w.cooldown=0;
        }
    }
}
