package bob;

import static bob.Setup.*;
import java.util.*;
import java.nio.file.*;
import java.nio.charset.StandardCharsets;
import java.security.MessageDigest;
import org.firstinspires.ftc.teamcode.pollen.PollenConfig;
import org.firstinspires.ftc.teamcode.pollen.PollenFieldGeometry;

final class Report {
    // Fixed ASCII field names and internal labels. No arbitrary user-provided strings.
    static String hash(String text) {
        try {return HexFormat.of().formatHex(MessageDigest.getInstance("SHA-256").digest(text.getBytes(StandardCharsets.UTF_8))).substring(0,16);}
        catch(Exception e){throw new IllegalStateException(e);}
    }
    /** Fixed facts the browser needs before the first drill: distances in inches, ticks per second. */
    static String defaults() {
        var red = standard('R', 31452);
        return new Json()
            .put("profile", red.line()).put("hz", HZ).put("autoTicks", AUTO_TICKS).put("teleOpTicks", TELEOP_TICKS)
            .put("startX", red.startX()).put("startY", Field.START_Y)
            .put("hiveX", red.hiveX()).put("cellY", CELL_Y).put("height", TARGET_Z)
            .put("halfX", Shot.HALF_X).put("halfY", Shot.HALF_Y)
            .put("wall", PollenFieldGeometry.END_WALL_INCHES)
            .put("obstacles", Json.list(Field.obstacles.stream().map(Field.Obstacle::json).toList()))
            .put("loadingZone", Json.numbers(Field.LOADING_ZONE)).put("garden", Json.numbers(Field.GARDEN))
            .put("autoPath", Json.list(Field.autoPath(PRIMARY)))
            .put("secondaryPath", Json.list(Field.autoPath(SECONDARY)))
            .put("flowers", Json.list(Arrays.stream(Field.FLOWERS).map(Json::numbers).toList()))
            .toString();
    }

    /**
     * One recorded tick, as the browser sees it. Every value has a name here, and the files in
     * sim/web read the same names. Inches, clockwise degrees, seconds and ticks.
     */
    private static Json frameFields(World w) {
        var track = w.brain.track;
        var command = w.command;
        var out = new Json().put("tick", w.tick).put("limit", w.cfg.limit());
        out.put("auto", w.inAuto()).put("points", w.points());
        if (w.robot != null) out.put("robot", pollenBot(w.robot));
        out.put("notes", String.join(" | ", w.notices));
        // Where Bob really is, then where his odometry says he is.
        out.put("pose", Json.numbers(w.x, w.y, w.h));
        out.put("parked", w.parked());
        out.put("odometry", new Json()
            .put("pose", Json.numbers(round2(w.odo.x()), round2(w.odo.y()), round2(w.odo.h())))
            .put("valid", w.odo.valid()));
        out.put("motion", new Json()
            .put("vx", round2(w.vx)).put("vy", round2(w.vy))
            .put("turnRate", round2(w.omega)).put("travelled", round2(w.distance)));
        out.put("hive", new Json()
            .put("raised", w.face).put("tippingTicks", w.tipping).put("tipTicks", w.tipDuration)
            .put("inside", w.inside).put("nectar", w.nectar).put("needed", w.need)
            .put("tips", w.tips).put("partnerTips", w.partnerTips));
        // aim is what the mechanism is doing. goal is what the controller asked for.
        out.put("aim", new Json()
            .put("yaw", round2(w.yaw)).put("hood", round2(w.hood)).put("speed", round2(w.speed))
            .put("heading", round2(command.desired())).put("range", round2(command.range()))
            .put("readiness", command.score()));
        out.put("goal", new Json()
            .put("yaw", round2(command.yaw())).put("hood", round2(command.hood()))
            .put("speed", round2(command.speed())).put("flightSeconds", round2(command.time())));
        out.put("camera", new Json()
            .put("state", track.state).put("ageMs", track.last < 0 ? -1 : (w.tick - 1 - track.last) * 1000 / HZ)
            .put("firstTag", track.cluster).put("tagMask", track.mask).put("side", track.sign)
            .put("hiveX", round2(track.px)).put("hiveY", round2(track.py))
            .put("bearing", round2(track.rawBearing)).put("correction", round2(track.correction)));
        out.put("balls", new Json()
            .put("load", w.load).put("collected", w.picked).put("released", w.released)
            .put("scored", w.made).put("missed", w.missed).put("blocked", w.blocked));
        out.put("feeder", new Json()
            .put("intake", w.intake).put("pendingTicks", w.pending)
            .put("cooldownTicks", w.cooldown).put("jammed", w.jammed));
        out.put("wheels", Json.numbers(w.wheels));
        out.put("why", w.why()).put("event", w.event).put("eventCount", w.events.size());
        out.put("floor", Json.list(w.floor.stream()
            .map(p -> Json.numbers(round2(p.x()), round2(p.y()))).toList()));
        out.put("flowers", Json.list(Arrays.stream(w.flowers).boxed().toList()));
        out.put("air", Json.list(w.air.stream().map(b -> inFlight(b, (w.tick - b.start()) * DT)).toList()));
        return out;
    }

    private static Json.Raw inFlight(World.Ball b, double t) {
        return Json.numbers(round2(b.x() + b.vx() * t), round2(b.y() + b.vy() * t), round2(b.z(t)));
    }

    private static Json pollenBot(PollenPractice robot) {
        return new Json()
            .put("tps", round2(robot.measuredTps)).put("target", round2(robot.targetTps))
            .put("drainerDown", robot.down).put("arm", round2(robot.arm)).put("roller", round2(robot.roller))
            .put("feeding", robot.feeding).put("marks", robot.marks.scored())
            .put("phase", robot.circle.phase().toString());
    }

    static String frame(World w) { return frameFields(w).toString(); }

    /** The frame, plus the ball that left and every ball judged during this tick. */
    static String snapshot(World w) {
        var out = frameFields(w);
        if (w.log.isEmpty()) return out.toString();
        boolean asked = w.robot != null ? w.robot.roller > 0 : w.log.get(w.log.size() - 1).held(Input.IN);
        out.put("intakeRequest", asked);
        if (w.departure != null) out.put("release", Shot.departure(w.departure));
        if (!w.arrivals.isEmpty()) out.put("arrivals", Json.list(w.arrivals.stream()
            .map(a -> Shot.arrival(a.ball(), a.result())).toList()));
        return out.toString();
    }

    static final String columns="profile,seed,collected,released,settled,missed,airborne,tips,partner_tips,full_s,ready_s,travel_in,first_ready_s,build,control,settings,settings_digest,model_status";
    static String summary(World w) {
        return w.cfg.profile()+","+w.cfg.seed()+","+w.picked+","+w.released+","+w.made+","+w.missed+","+w.air.size()+","+w.tips+","+w.partnerTips+","+
            round2(w.fullTicks*DT)+","+round2(w.readyTicks*DT)+","+round2(w.distance)+","+(w.firstReady<0?"":round2(w.firstReady*DT))+","+BUILD+","+PollenConfig.BUILD+","+
            w.cfg.line().replace(',', '|')+","+hash(w.cfg.line())+",estimated";
    }
    static String tape(World w) {
        var s=new StringBuilder(BUILD+" "+PollenConfig.BUILD+"\n"+w.cfg.line()+"\n");
        for(Input i:w.log)s.append(i.line()).append('\n');
        return s.toString();
    }
    static World replay(String tape,boolean frames,StringBuilder out){
        var rows=tape.strip().split("\\R");
        if(rows.length<2||!rows[0].equals(BUILD+" "+PollenConfig.BUILD)||rows.length>Setup.parse(rows[1]).limit()+2)
            throw new IllegalArgumentException("Use a replay from "+BUILD+" / "+PollenConfig.BUILD+" within its run length, or record a new run.");
        var w=new World(Setup.parse(rows[1]));
        if(frames)out.append(snapshot(w)).append('\n');
        for(int i=2;i<rows.length;i++){
            w.step(Input.parse(rows[i]));
            if(frames)out.append(snapshot(w)).append('\n');
        }
        return w;
    }
    /** Matched commands, not matched physical paths. Driver input remains unchanged. */
    static String compareTape(String text){
        World source=replay(text,false,null);
        if(source.cfg.robot())throw new IllegalArgumentException("PollenBot controls differ from the lab's. Compare A–D lab tapes only.");
        var csv=new StringBuilder(columns+"\n");
        for(char p:"ABCD".toCharArray()){
            var w=new World(source.cfg.variant(p,source.cfg.seed()));
            for(Input u:source.log)w.step(u);
            csv.append(summary(w)).append('\n');
        }
        return csv.toString();
    }
    /** One AUTO without a browser: when each phase began, how long it took, and how it ended. */
    static String autoPhases(Setup c){
        if(!c.match())throw new IllegalArgumentException("Choose a run that starts with AUTO");
        var w=new World(c);
        var csv=new StringBuilder("phase,start_s,seconds\n");
        String phase="";
        int began=0;
        while(w.inAuto()){
            w.step(Input.IDLE);
            if(w.auto.phase.equals(phase) && w.inAuto())continue;
            if(!phase.isEmpty())csv.append(phase).append(',').append(round2(began*DT)).append(',').append(round2((w.tick-began)*DT)).append('\n');
            phase=w.auto.phase;
            began=w.tick;
        }
        return csv+"RESULT,released="+w.released+" scored="+w.made+" collected="+w.picked+" aboard="+w.load
            +" fifth="+w.blocked+" points="+w.points()+",auto_points="+w.autoPoints+'\n';
    }
    static World run(Setup c){
        var driver=new Pilot();
        var w=new World(c);
        while(w.tick<c.limit())w.step(driver.drive(w));
        return w;
    }
    static String batch(Setup c,int count){
        if(count<1||count>500)throw new IllegalArgumentException("Choose 1–500 seeds");
        var csv=new StringBuilder(columns+"\n");
        for(int i=0;i<count;i++)for(char p:"ABCD".toCharArray())
            csv.append(summary(run(c.variant(p,(c.seed()+i)&0x7fffffff)))).append('\n');
        return csv.toString();
    }
}
