package bob;

import static bob.Setup.*;
import java.util.*;
import java.nio.file.*;
import java.nio.charset.StandardCharsets;
import java.security.MessageDigest;
import org.firstinspires.ftc.teamcode.pollen.PollenConfig;

final class Report {
    // Fixed ASCII field names and internal labels. No arbitrary user-provided strings.
    static String hash(String text) {
        try {return HexFormat.of().formatHex(MessageDigest.getInstance("SHA-256").digest(text.getBytes(StandardCharsets.UTF_8))).substring(0,16);}
        catch(Exception e){throw new IllegalStateException(e);}
    }
    static String defaults(){
        var obstacles=new StringJoiner(",","[","]");
        for(var obstacle:Field.obstacles)obstacles.add(obstacle.json());
        return "{\"autoPath\":"+Field.primaryPath()+",\"startY\":"+Field.START_Y+",\"obstacles\":"+obstacles+",\"startX\":"+standard('R',1).startX()+",\"profile\":\""+standard('R',31452).line()+"\",\"hz\":"+HZ+",\"limit\":"+LIMIT+
                ",\"cellY\":"+CELL_Y+",\"hiveX\":"+standard('R',1).hiveX()+
                ",\"wall\":"+org.firstinspires.ftc.teamcode.pollen.PollenFieldGeometry.END_WALL_INCHES+
                ",\"height\":"+TARGET_Z+",\"halfX\":"+Shot.HALF_X+",\"halfY\":"+Shot.HALF_Y+"}";
    }

    static String robotState(PollenPractice robot){
        if(robot==null)return "";
        return ",\"robot\":{\"tps\":"+round2(robot.measuredTps)+",\"target\":"+round2(robot.targetTps)+
            ",\"drainerDown\":"+robot.down+",\"arm\":"+round2(robot.arm)+",\"roller\":"+round2(robot.roller)+
            ",\"feeding\":"+robot.feeding+",\"marks\":"+robot.marks.scored()+",\"phase\":\""+robot.circle.phase()+"\"}";
    }

    static String frame(World w) {
        var b=w.brain.track;
        var c=w.command;
        StringBuilder s=new StringBuilder(1024);
        for(var p:w.floor) s.append('[').append(round2(p.x())).append(',').append(round2(p.y())).append("],");
        if(!w.floor.isEmpty())s.setLength(s.length()-1);
        s.append("],\"air\":[");
        for(var p:w.air){
            double t=(w.tick-p.start())*DT;
            s.append('[').append(round2(p.x()+p.vx()*t)).append(',').append(round2(p.y()+p.vy()*t))
             .append(',').append(round2(p.z(t))).append("],");
        }
        if(!w.air.isEmpty())s.setLength(s.length()-1);
        return "{\"tick\":"+w.tick+robotState(w.robot)+",\"notes\":\""+String.join(" | ",w.notices)+"\""+",\"pose\":["+w.x+","+w.y+","+w.h+
            "],\"odo\":["+round2(w.odo.x())+","+round2(w.odo.y())+","+round2(w.odo.h())+","+w.odo.valid()+
            "],\"hive\":["+w.face+","+w.tipping+","+w.inside+","+w.need+","+w.tips+","+w.partnerTips+","+w.tipDuration+
            "],\"motion\":["+round2(w.vx)+","+round2(w.vy)+","+round2(w.omega)+","+round2(w.distance)+
            "],\"aim\":["+round2(w.yaw)+","+round2(w.hood)+","+round2(w.speed)+","+round2(c.desired())+","+round2(c.range())+","+c.score()+
            "],\"goal\":["+round2(c.yaw())+","+round2(c.hood())+","+round2(c.speed())+","+round2(c.time())+
            "],\"cam\":["+b.mask+","+b.cluster+","+b.sign+","+(b.last<0?-1:(w.tick-1-b.last)*20)+",\""+b.state+"\","+round2(b.px)+","+round2(b.py)+","+round2(b.rawBearing)+","+round2(b.correction)+
            "],\"balls\":["+w.load+","+w.picked+","+w.released+","+w.made+","+w.missed+","+w.blocked+
            "],\"motor\":["+w.intake+","+w.pending+","+w.cooldown+","+w.jammed+"],\"wheels\":"+Arrays.toString(w.wheels)+
            ",\"why\":\""+w.why()+"\",\"event\":\""+w.event+"\",\"seq\":"+w.events.size()+",\"floor\":["+s+"]}";
    }
    // Send one departure and all
    // arrivals in this tick, even when two flights finish out of order.
    static String snapshot(World w){
        String old=frame(w);
        if(w.log.isEmpty())return old;
        var text=new StringBuilder(old.substring(0,old.length()-1));
        text.append(",\"intakeRequest\":").append(w.robot!=null?w.robot.roller>0:w.log.get(w.log.size()-1).held(Input.IN));
        if(w.departure!=null)text.append(",\"release\":").append(Shot.departure(w.departure));
        if(!w.arrivals.isEmpty()){
            StringJoiner results=new StringJoiner(",","[","]");
            for(var a:w.arrivals)results.add(Shot.arrival(a.ball(),a.result()));
            text.append(",\"arrivals\":").append(results);
        }
        return text.append('}').toString();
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
        if(rows.length<2||!rows[0].equals(BUILD+" "+PollenConfig.BUILD)||rows.length>LIMIT+2)
            throw new IllegalArgumentException("Use a replay from "+BUILD+" / "+PollenConfig.BUILD+" within the drill length, or record a new run.");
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
        if(source.cfg.robot())throw new IllegalArgumentException("Lab controls differ from v88. Compare A–D lab tapes only.");
        var csv=new StringBuilder(columns+"\n");
        for(char p:"ABCD".toCharArray()){
            var w=new World(source.cfg.variant(p,source.cfg.seed()));
            for(Input u:source.log)w.step(u);
            csv.append(summary(w)).append('\n');
        }
        return csv.toString();
    }
    static World run(Setup c){
        var driver=new Pilot();
        var w=new World(c);
        while(w.tick<LIMIT)w.step(driver.drive(w));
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
