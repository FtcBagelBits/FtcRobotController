package bob;

import static bob.Input.*;
import static bob.Setup.*;
import static java.lang.Math.*;

final class Checks {
    static int checks;
    static void check(boolean ok,String name) {
        if(!ok)throw new AssertionError(name);
        checks++;
    }
    static void drive(World w,int count,int mask){
        for(int i=0;i<count;i++)w.step(new Input(0,0,0,mask));
    }
    static void run(){
        // Use a known fixture for sensor and controller edge cases, independent of team presets.
        var cfg=Setup.parse("C,1,31452,360,270,80,5,140,100,82,65,1,0,12.0");
        var w=new World(cfg);
        drive(w,30,0);
        check(w.brain.track.locked && w.brain.track.sign==1,"Initial lock");
        check(w.brain.track.cluster==34,"Red audience cluster");
        check(w.load==4&&w.released==0,"Hands off");
        drive(w,25,HALF);
        check(w.brain.track.mask==12 && abs(w.brain.track.correction-4)<.01,"Partial tag correction");
        drive(w,25,BLIND);
        check(!w.brain.track.locked,"Stale vision");
        drive(w,30,BLIND|AUTO);
        check(w.released==0,"Stale feed blocked");
        drive(w,20,0);
        drive(w,1,AUTO);
        check(w.pending>0,"Ready accepts command");
        drive(w,1,0);
        check(w.pending==0 && w.released==0,"Cancelled before departure");
        drive(w,1,JAM);
        drive(w,20,AUTO);
        check(w.jammed && w.released==0,"Jam holds");
        drive(w,1,REVERSE);
        check(!w.jammed,"Jam recovery");
        drive(w,1,TIP);
        check(w.tipping>0 && w.tipping<LIMIT-HZ,"Finite partner tip interval");
        int duration=w.tipDuration;
        drive(w,duration-1,AUTO);
        check(w.tipping==1 && w.face==1 && w.tipDuration==duration,"Tip lasts through its penultimate tick");
        drive(w,1,AUTO);
        check(w.tipping==0 && w.face==-1,"Cell changes on the recorded tip duration");
        drive(w,HZ,AUTO);
        check(w.face==-1&&w.tips==1&&w.brain.track.sign==-1,"Partner tip and alternate target");
        check(w.released==0,"No auto shot from behind");
        var stalled=new World(cfg);
        for(int i=0;i<70;i++)stalled.step(new Input(1,0,0,ODO|AUTO));
        check(stalled.y==59&&stalled.released==0,"Odometry fault");
        var intake=new World(cfg);
        intake.floor.add(new World.Floor(intake.x,intake.y-9));
        drive(intake,30,IN);
        check(intake.load==4&&intake.blocked>0&&intake.picked==0,"Four-ball cap");
        var blue=new World(Setup.parse(cfg.line().replace("C,1,","C,-1,")));
        drive(blue,30,0);
        check(blue.brain.track.cluster==42 && blue.brain.track.locked,"Blue alliance");
        var stale=new World(Setup.parse(cfg.line().replace(",80,5,",",300,5,")));
        drive(stale,100,AUTO);
        check(stale.released==0 && !stale.brain.track.locked,"Image older than 200 ms");
        var stationary=new World(cfg);
        for(int i=0;i<10*HZ && stationary.tips==0;i++)drive(stationary,1,AUTO);
        check(stationary.made>=3 && stationary.tips==1,"Three deliveries tip opening cell");
        for(char p:"ABCD".toCharArray()){
            World first=Report.run(cfg.variant(p,31452));
            String tape=Report.tape(first);
            var replay=Report.replay(tape,false,null);
            check(first.events.equals(replay.events) && Report.frame(first).equals(Report.frame(replay)),p+" tape equivalence");
            check(first.tick==LIMIT && first.load==4+first.picked-first.released,p+" load");
            check(first.made+first.air.size()+first.missed==first.released,p+" flight accounting");
            check(first.made>0&&first.picked>0,p+" practice loop");
            String end=Report.frame(first);
            first.step(Input.IDLE);
            check(end.equals(Report.frame(first)),p+" clock cutoff");
        }
        var halfBaseline=new World(cfg.variant('A',31452));
        drive(halfBaseline,45,HALF);
        check(abs(halfBaseline.brain.track.px-cfg.hiveX())>2,"Baseline reveals visible-tag bias");
        var halfAdjusted=new World(cfg);
        drive(halfAdjusted,45,HALF);
        check(abs(halfAdjusted.brain.track.px-cfg.hiveX())<1,"Experimental offset corrects that bias");
        var stopped=new World(cfg.variant('B',31452));
        var moving=new World(cfg);
        for(int i=0;i<55;i++){
            var input=new Input(0,.28,0,AUTO);
            stopped.step(input);moving.step(input);
        }
        check(stopped.released==0&&moving.released>0,"Track and stop differs from moving controller");
        check(Report.compareTape(Report.tape(moving)).lines().count()==5,"Four comparison rows");
        var noIntake=new World(Setup.parse(cfg.line().replace(",82,65,",",0,65,")));
        noIntake.load=0;
        noIntake.floor.add(new World.Floor(noIntake.x,noIntake.y-9));
        drive(noIntake,50,IN);
        check(noIntake.load==0&&noIntake.picked==0,"Disabled capture");
        var travel=new World(Setup.parse(cfg.line().replace(",360,270,",",90,90,")));
        boolean bounded=true;
        for(int i=0;i<1500;i++){
            travel.step(new Input(.7,-.4,.6,AUTO|IN));
            bounded &= abs(travel.x)<62 && abs(travel.y)<62 && abs(travel.yaw)<=45
                    && travel.load<=4 && travel.load>=0;
        }
        check(bounded,"Travel, walls and load limits");
        try{Input.parse("NaN,1,0,0");check(false,"Reject NaN");}
        catch(IllegalArgumentException expected){check(true,"Invalid number rejected");}
        try{Report.replay("bob-lab-0\n"+cfg.line(),false,null);check(false,"Wrong version");}
        catch(IllegalArgumentException expected){check(true,"Wrong version rejected");}
        ShotChecks.run();
        var testHeight=Setup.parse(cfg.line().substring(0,cfg.line().lastIndexOf(','))+",11.5");
        check(testHeight.variant('D',42).releaseHeight()==11.5,"Height carried across profiles");
        var testWorld=new World(testHeight);
        drive(testWorld,35,0);
        int commandTick=testWorld.tick;
        drive(testWorld,6,FIRE);
        check(testWorld.pending==1 && testWorld.released==0,"140 ms feed still pending after 120 ms");
        drive(testWorld,1,FIRE);
        var flight=testWorld.departure;
        check(flight!=null&&flight.z(0)==11.5,"Flight starts at configured height");
        check(flight.feedStart()==commandTick && flight.start()+1==testWorld.tick &&
              Shot.departure(flight).contains("\"feedMs\":140.0"),"Review includes the command tick in feed time");
        check(Report.snapshot(testWorld).contains("\"height\":11.5")&&
              Report.snapshot(testWorld).contains("\"feedMs\":"),"Report exposes actual shot timing and height");
        check(Report.replay(Report.tape(testWorld),false,null).cfg.equals(testHeight),"Tape carries geometry");
        try{Setup.parse(cfg.line().substring(0,cfg.line().lastIndexOf(','))+",NaN");check(false,"Bad height");}
        catch(IllegalArgumentException expected){check(true,"Bad height rejected");}
        System.out.println(checks+" checks passed · "+BUILD);
    }
}
