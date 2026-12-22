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
        check(w.tipping>0 && w.tipping<TELEOP_TICKS-HZ,"Finite partner tip interval");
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
        check(abs(stalled.y-61.585)<1e-8&&stalled.released==0,"Odometry fault");
        var intake=new World(cfg);
        intake.floor.add(new World.Floor(intake.x,intake.y-9));
        drive(intake,30,IN);
        check(intake.load==4&&intake.blocked==1&&intake.picked==0,"Fifth ball stays out and counts once");
        var blue=new World(Setup.parse(cfg.line().replace("C,1,","C,-1,")));
        check(blue.h==-180 && blue.face==-1 && blue.x==10 && abs(blue.y+61.585)<1e-8,
              "Blue rotates the red AUTO primary start");
        drive(blue,30,0);
        check(blue.brain.track.cluster==42 && blue.brain.track.locked,"Blue alliance");
        var stale=new World(Setup.parse(cfg.line().replace(",80,5,",",300,5,")));
        drive(stale,100,AUTO);
        check(stale.released==0 && !stale.brain.track.locked,"Image older than 200 ms");
        var stationary=new World(cfg);
        for(int i=0;i<10*HZ && stationary.tips==0;i++)drive(stationary,1,AUTO);
        check(stationary.made>=3 && stationary.tips==1,"Three deliveries tip opening cell");
        for(char p:"RABCD".toCharArray()){
            World first=Report.run(cfg.variant(p,31452));
            String tape=Report.tape(first);
            var replay=Report.replay(tape,false,null);
            check(first.events.equals(replay.events) && Report.frame(first).equals(Report.frame(replay)),p+" tape equivalence");
            check(first.tick==TELEOP_TICKS && first.load==4+first.picked-first.released,p+" load");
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
        practiceControls();
        practiceRecovery();
        parking();
        endgame();
        matchAutos();
        launcherWheel();
        drivePhysics();
        var testHeight=Setup.parse(cfg.line().replace(",12.0,12.0,",",11.5,12.0,"));
        check(testHeight.variant('D',42).releaseHeight()==11.5,"Height carried across profiles");
        var testWorld=new World(testHeight);
        drive(testWorld,35,0);
        int commandTick=testWorld.tick;
        drive(testWorld,6,FIRE);
        check(testWorld.pending==1 && testWorld.released==0,"140 ms feed still pending after 120 ms");
        drive(testWorld,1,FIRE);
        var flight=testWorld.departure;
        check(flight!=null&&flight.z(0)==11.5,"Flight starts at configured height");
        check(flight.feedStart()==commandTick && flight.start()==testWorld.tick &&
              Shot.departure(flight).toString().contains("\"feedMs\":140.0"),"Review includes the command tick in feed time");
        check(Report.snapshot(testWorld).contains("\"height\":11.5")&&
              Report.snapshot(testWorld).contains("\"feedMs\":"),"Report exposes actual shot timing and height");
        check(Report.replay(Report.tape(testWorld),false,null).cfg.equals(testHeight),"Tape carries geometry");
        try{Setup.parse(cfg.line().replace(",12.0,12.0,",",NaN,12.0,"));check(false,"Bad height");}
        catch(IllegalArgumentException expected){check(true,"Bad height rejected");}
        System.out.println(checks+" checks passed · "+BUILD);
    }

    static void practiceControls(){
        Setup cfg=standard('R',31452);
        World w=new World(cfg);
        drive(w,HZ,0);
        check(w.speed==0 && w.robot.measuredTps==0 && !w.intake,"R starts at rest");
        drive(w,1,AUTO);
        check(w.robot.aim.active() && w.robot.circle.active(),"Circle starts a real aim");
        for(int i=0;i<4*HZ && !w.robot.feeding;i++)drive(w,1,0);
        check(w.robot.feeding && w.robot.measuredTps>=.96*w.robot.targetTps,"Tap continues to spin-up");
        int feedFrame=w.tick;
        drive(w,145,0);
        check(w.robot.feeding && w.released>0 && w.yaw==0,"Continuous feed and fixed launcher");
        while(w.robot.feeding && w.tick<feedFrame+160)drive(w,1,0);
        check(!w.robot.feeding && abs(w.tick-feedFrame-150)<=1,"Three second Circle window");
        drive(w,1,MORE);
        drive(w,4,MORE);
        check(w.robot.marks.scored()==1,"D-pad marks once per press");
        drive(w,1,FEWER);
        check(w.robot.marks.scored()==0,"D-pad corrects score");
        var replay=Report.replay(Report.tape(w),false,null);
        check(Report.frame(replay).equals(Report.frame(w)) && w.events.equals(replay.events),"R replay");

        w=new World(cfg);
        drive(w,1,FIRE);
        check(!w.robot.feeding && w.robot.targetTps>0,"R1 starts from rest");
        drive(w,HZ-1,FIRE);
        check(!w.robot.feeding && w.released==0,"R1 waits for speed");
        drive(w,16,FIRE);
        check(w.robot.feeding && w.released>0,"R1 continuous after spin-up");
        drive(w,1,0);
        check(!w.robot.feeding && w.robot.targetTps==0 && w.pending==0,"R1 release stops feed");
        drive(w,2,CROSS);
        drive(w,1,L1|JAM);
        check(w.robot.down && w.robot.roller==1 && w.jammed && !w.robot.manual.reversing,"Drainer blocks L1");
        drive(w,1,L1|SQUARE);
        check(!w.robot.down && w.robot.manual.reversing && !w.jammed,"Raise to clear");
        w.step(new Input(0,0,0,0,.37));
        check(w.robot.roller==.37,"Analog R2");
        w.step(new Input(0,0,0,0,-.45));
        check(w.robot.roller==-.45,"Analog L2");
        drive(w,1,AUTO);
        w.step(new Input(0,0,.3,0));
        check(!w.robot.circle.active() && !w.robot.aim.active(),"Turn cancels Circle");
        drive(w,1,AUTO);
        drive(w,1,FIRE);
        check(!w.robot.circle.active() && w.robot.manual.launching,"R1 cancels Circle");
        drive(w,HZ,BLIND);
        drive(w,1,BLIND|AUTO);
        check(w.robot.circle.active() && w.robot.pose.hive.known(),"Camera dropout uses stored anchor");
        drive(w,1,ODO|BLIND);
        check(!w.robot.circle.active() && !w.robot.pose.hive.known(),"Position loss invalidates anchor");
        drive(w,2,BLIND|AUTO);
        check(!w.robot.circle.active(),"Blind aim refused without anchor");
        for(int side:new int[]{1,-1}){
            w=new World(Setup.parse("R,"+side+",1,360,270,80,0,140,0,82,65,0,0,12"));
            w.h=wrap(w.cfg.startHeading()+12);
            drive(w,30,0);
            drive(w,1,AUTO);
            drive(w,180,0);
            check(w.released>0 && abs(wrap(w.h-w.cfg.startHeading()))<6 && w.yaw==0,"Chassis aim on side "+side);
        }
    }

    /** What the driver keeps when something goes wrong. Same rules as PollenDriverAim and PollenBot. */
    static void practiceRecovery(){
        World w=new World(standard('R',31452));
        drive(w,30,0);
        check(w.robot.pose.hive.known(),"Camera teaches the cell position");
        double y=w.y;
        for(int i=0;i<HZ;i++)w.step(new Input(1,0,0,ODO));
        check(y-w.y>20,"Sticks work without the Pinpoint");
        drive(w,3*HZ,ODO|FIRE);
        check(w.released>0,"R1 shoots without the Pinpoint");
        drive(w,1,ODO|AUTO);
        check(!w.robot.aim.active() && !w.robot.circle.active(),"Circle needs the Pinpoint");
        drive(w,HZ,BLIND);
        check(Double.isFinite(w.robot.pose.heading) && !w.robot.pose.hive.known(),"Recovery waits for a new sighting");

        for(int button:new int[]{FIRE,L1}){
            w=new World(standard('R',31452));
            w.h=25;
            drive(w,30,0);
            drive(w,5,AUTO);
            drive(w,1,button);
            check(!w.robot.circle.active() && w.robot.aim.active(),"R1 and L1 take the launcher, not the turn");
            w.step(new Input(0,0,.3,0));
            check(!w.robot.aim.active(),"The turn stick ends the turn");
        }
    }

    static void parking(){
        // Default park nodes for both AUTO plans, then the start and the wrong corner.
        for(int side:new int[]{-1,1}){
            check(Field.parked(-56*side,-26*side,0,side) && Field.parked(-56*side,-47*side,0,side),"AUTO park spots count");
            check(!Field.parked(-10*side,Field.START_Y*side,0,side) && !Field.parked(-60*side,-60*side,0,side)
                    && !Field.parked(56*side,26*side,0,side),"Start, corner and the other alliance do not");
        }
    }

    /** The scores must reproduce the coach's shoot-or-park table: tip gains of 12, 10, 8 and 6. */
    static void endgame(){
        for(int inCell=FEWEST_IN_CELL;inCell<=MOST_IN_CELL;inCell++){
            World w=new World(standard('R',inCell).starting(inCell));
            check(w.load==4 && w.inside==inCell && Field.clear(w.x,w.y,w.h),"Endgame start");
            w.x=w.y=0; // away from the loading zone
            int before=w.points();
            check(before==2*inCell,"Balls waiting in the cell count two each");
            while(w.tipping==0){w.inside++;if(w.inside>=w.need)w.tip(false);}
            check(w.points()-before==20-2*inCell,"Gain if tipped");
            drive(w,2000,0);
            check(w.tick==30*HZ,"Endgame lasts 30 seconds");
        }
        World home=new World(standard('R',1).starting(4));
        home.x=-56;home.y=-26;home.h=0;
        check(home.points()==8+5,"A park adds five");
    }

    static World auto(int start,int side,int partner,int seed){
        World w=new World(Setup.parse("R,"+side+","+seed+",360,270,80,5,140,100,82,65,1,"+partner+",12.0,12.0,650,"+start));
        while(w.inAuto())w.step(Input.IDLE);
        return w;
    }

    /** The robot's own AUTO must leave, park and mirror exactly, whatever the partner does. */
    static void matchAutos(){
        for(int start:new int[]{PRIMARY,SECONDARY})for(int partner:new int[]{0,5,9})for(int seed=1;seed<=5;seed++){
            World red=auto(start,1,partner,seed),blue=auto(start,-1,partner,seed);
            check(red.autoPoints==8 && blue.autoPoints==8,"AUTO leaves and parks");
            check(red.blocked==0 || start==SECONDARY,"Primary AUTO meets no fifth ball");
            check(abs(red.x+blue.x)<1e-6 && abs(red.y+blue.y)<1e-6 && red.points()==blue.points(),"Blue AUTO mirrors red");
        }
        World primary=auto(PRIMARY,1,0,31452);
        check(primary.tips==1 && primary.picked>=3 && primary.flowers[1]<=1,"Primary opens the hive and drains our side flower");
        World waiting=auto(SECONDARY,1,0,31452);
        check(waiting.released==0 && waiting.load==4,"Secondary keeps its preloads without a partner tip");
        World secondary=auto(SECONDARY,1,5,31452);
        check(secondary.partnerTips==1 && secondary.released>=4 && secondary.flowers[0]<=1,"Secondary shoots after the tip and drains the wall flower");

        // TeleOp follows, and the whole match survives a saved tape.
        primary.step(new Input(1,0,0,0));
        check(!primary.inAuto() && primary.command.why().length()>0 && !primary.robot.down,"The driver takes over at 30 s");
        World match=Report.run(standard('R',31452).starting(PRIMARY));
        check(match.tick==150*HZ && Report.frame(Report.replay(Report.tape(match),false,null)).equals(Report.frame(match)),"Match tape");
        check(Setup.parse("R,1,31452,360,270,80,5,140,100,82,65,1,0,12.0,12.0,650").start()==DRILL,"A profile without a start is a drill");
        try{Setup.parse(standard('A',1).line().replaceAll("0$","1"));check(false,"Lab AUTO");}
        catch(IllegalArgumentException expected){check(true,"The lab profiles have no AUTO");}
    }

    static void launcherWheel(){
        World w=new World(standard('R',31452));
        double full=0;
        while(w.released==0){
            full=w.robot.measuredTps;
            drive(w,1,FIRE);
        }
        check(full-w.robot.measuredTps>30,"Each ball slows the wheel");
        double released=w.robot.measuredTps;
        drive(w,HZ,0);
        check(w.robot.measuredTps>released-100,"The heavy wheel coasts first");
        drive(w,2*HZ,0);
        check(w.robot.measuredTps<61,"Then the robot's brake stops it");
    }

    static void drivePhysics(){
        World w=new World(standard('R',1));
        World diagonal=new World(w.cfg);
        diagonal.h=45;
        for(World test:new World[]{w,diagonal}){
            test.wheels=new double[]{1,1,1,1};
            for(int i=0;i<50;i++)Drive.integrate(test,.005,12,false);
        }
        check(abs(hypot(w.vx,w.vy)-hypot(diagonal.vx,diagonal.vy))<1e-8,"Traction independent of heading");
        for(int i=0;i<300;i++)Drive.integrate(w,.005,12,false);
        check(abs(w.vy+57.9)<.1,"Forward speed at 12 V");
        double y=w.y;
        w.wheels=new double[4];
        for(int i=0;i<200;i++)Drive.integrate(w,.005,12,false);
        check(abs(w.vy)<.01 && y-w.y>9 && y-w.y<16,"Braking distance at full speed");
        for(int side:new int[]{-1,1}){
            w=new World(w.cfg);
            w.x=side*23.5;w.y=48;
            for(int i=0;i<150;i++)w.step(new Input(1,0,0,0));
            check(abs(w.y-28.47)<1e-6 && w.vy==0,"Blocked by foot bar "+side);
            check(!Field.clear(side*23,side*60,0) && !Field.clear(side*60,-side*23,0),
                  "Both wall flowers block the chassis "+side);
            check(Field.clear(side*9,0,45),"Open lane under elevated cells "+side);
        }
        var random=new java.util.Random(7);
        boolean legal=true;
        for(int i=0;i<300;i++){
            Input u=new Input(random.nextDouble()*2-1,random.nextDouble()*2-1,random.nextDouble()*2-1,0);
            for(int j=0;j<18;j++){
                w.step(u);
                legal &= Field.clear(w.x,w.y,w.h);
            }
        }
        check(legal,"Chassis remains clear of obstacles and inside perimeter");
    }
}
