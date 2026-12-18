package bob;

import java.util.*;
import org.firstinspires.ftc.teamcode.pollen.PollenFacing;
import static java.lang.Math.*;
import static bob.Setup.*;
import static bob.Input.*;
import static bob.Vision.*;

/** A two-minute solo drill, with a partner-tip fixture. +X right, +Y down. */
final class World {
    // Practice assumptions. See docs/HANDOFF.md for measurement status.
    static final int TIP_TICKS=65, PICKUP_RETRY_TICKS=14, FULL_RETRY_TICKS=18;
    static final double INTAKE_MIN_IN=5, INTAKE_MAX_IN=11, INTAKE_HALF_WIDTH_IN=8;
    static final double ELEVATION_SD_DEG=.85, YAW_SD_DEG=1.7, SPEED_SD_FRACTION=.023;
    record Floor(double x,double y){}
    record Ball(double x,double y,double vx,double vy,double vz,int start,int end,int face,int id,double heading,boolean auto,
                double releaseHeight,int feedStart, double chassisX,double chassisY){
        // If the opening is beyond reach, show the flight up to its apex.
        double flightSeconds(){return Shot.flightSeconds(vz,releaseHeight);}
        double arrivalTick(){return start+flightSeconds()*HZ;}
        double z(double dt){return releaseHeight+vz*dt-GRAVITY*.5*dt*dt;}
    }
    Ball departure;
    record Arrival(Ball ball,Shot.Result result){}
    final List<Arrival> arrivals=new ArrayList<>();
    final Setup cfg;
    final Brain brain;
    final PollenPractice robot;
    final Vision camera;
    final Random shotRandom,intakeRandom;
    final List<Floor> floor=new ArrayList<>();
    final List<Ball> air=new ArrayList<>();
    final List<String> events=new ArrayList<>();
    final List<String> notices=new ArrayList<>();
    final List<Input> log=new ArrayList<>();
    final Map<String,Integer> waits=new TreeMap<>();
    int tick,face=1,tipping,tipDuration,load=4,inside,need=3,tips,partnerTips,made,released,picked,missed,blocked;
    int feedStart,pending,cooldown,intakeTimer,firstReady=-1,fullTicks,readyTicks;
    boolean automatic,jammed,blind,intake;
    double x,y,h,vx,vy,omega,yaw,hood=69,speed,distance;
    double driftX,driftY,headingError;
    final Random driftRandom;
    double[] wheels={0,0,0,0};
    Pose odo;
    Brain.Command command;
    String event="Ready for practice";
    World(Setup c){
        robot=c.robot()?new PollenPractice(c):null;
        cfg=c;brain=new Brain(c);camera=new Vision(c);
        driftRandom=new Random(c.seed()+117L);
        shotRandom=new Random(c.seed()+13L);intakeRandom=new Random(c.seed()+97L);
        x=cfg.startX();y=Field.START_Y*cfg.side();h=cfg.startHeading();face=cfg.side();
        // Loose-pollen practice layout, intentionally not a competition starting field.
        for(int side:new int[]{-1,1}){
            for(int j=0;j<4;j++){
                floor.add(new Floor((j*6+31)*cfg.side(),side*46));
                floor.add(new Floor(-(j*6+31)*cfg.side(),side*36));
            }
            floor.add(new Floor(3*cfg.side(),side*43));
            floor.add(new Floor(13*cfg.side(),side*31));
        }
        odo=pose(true);
        command=robot!=null ? robot.step(this,Input.IDLE,null) : brain.step(0,Input.IDLE,odo,null,new Brain.Feedback(0,69,0,4,false,0));
    }
    Pose pose(boolean valid){return new Pose(x,y,h,vx,vy,omega,valid);}
    void announce(String msg){event=msg;notices.add(msg);events.add(tick+" "+msg);}
    void tip(boolean partner){
        if(tipping>0)return;
        tipping=TIP_TICKS;tips++;
        if(partner)partnerTips++;
        tipDuration=tipping;
        announce(partner?"Partner tipped hive":"Hive tipped");
    }
    void flip(){
        for(int i=0;i<inside;i++) {
            double a=2*PI*i/max(1,inside);
            floor.add(new Floor(cfg.hiveX()+14*cos(a),face*(34+10*sin(a))));
        }
        inside=0;need=8;face=-face;
        announce("Cell up · "+(face==1?"audience":"scoring"));
    }
    void step(Input u){
        if(tick>=LIMIT)return;
        notices.clear();departure=null;arrivals.clear();
        log.add(u);
        if(tipping>0 && --tipping==0)flip();
        if(u.held(TIP) || (cfg.partner()>0 && tick>0 && tick%(cfg.partner()*HZ)==0))tip(true);
        if(u.held(JAM)){jammed=true;announce("Feeder jam");}
        if(robot==null && u.held(REVERSE)&&jammed){jammed=false;announce("Jam cleared");}
        blind=u.held(BLIND);
        odo=new Pose(x+driftX,y+driftY,wrap(h+headingError),vx,vy,omega,!u.held(ODO));
        Exposure e=camera.sample(tick,pose(true),odo,yaw,tipping>0?0:face,u);
        if(robot!=null){
            brain.track.update(tick,e);
            command=robot.step(this,u,e);
        } else command=brain.step(tick,u,odo,e,new Brain.Feedback(yaw,hood,speed,load,pending>0||cooldown>0||jammed,pending));
        if(!jammed && (command.why().equals("Ready")||command.why().equals("Auto release"))) {
            if(firstReady<0)firstReady=tick;
            readyTicks++;
        }else if(load>0&&u.held(AUTO))waits.merge(command.why(),1,Integer::sum);
        if(load==4)fullTicks++;
        if(robot!=null)robot.feed(this);
        else labFeed(u);
        wheels=PollenFacing.mix(u.forward(),u.right(),command.turn());
        if(robot!=null)for(int i=0;i<4;i++)wheels[i]*=robot.tuning.driveScale();
        if(!odo.valid())Arrays.fill(wheels,0);
        double oldX=x, oldY=y;
        for(int i=0;i<4;i++)physics(DT/4);
        // Simulated encoder scale error in the robot frame and seeded gyro random walk.
        double forward=(x-oldX)*sn(h)-(y-oldY)*cs(h);
        double right=(x-oldX)*cs(h)+(y-oldY)*sn(h);
        driftX+=cfg.drift()*(.003*forward*sn(h)-.004*right*cs(h));
        driftY-=cfg.drift()*(.003*forward*cs(h)+.004*right*sn(h));
        headingError+=cfg.drift()*.08*sqrt(DT)*driftRandom.nextGaussian();
        if(pending>0 && --pending==0)launch();
        collect(u);
        tick++;
        settle();
    }
    void labFeed(Input u){
        if(cooldown>0)cooldown--;
        if(pending>0 && (jammed || !odo.valid() || u.held(REVERSE) ||
                automatic && (!u.held(AUTO)||abs(u.turn())>=.12||!brain.track.locked||!brain.track.state.equals("UP")))){
            pending=0; announce("Feed cancelled");
        } else if(pending==0 && command.feed()){
            feedStart=tick;
            pending=cfg.feedTicks();automatic=!u.held(FIRE);
            announce(automatic?"Auto feed":"Manual feed");
        }
    }
    void physics(double dt){
        Drive.integrate(this,dt,cfg.volts(),true);
        double adj=command.yaw();
        if(cfg.range()==360)adj=yaw+wrap(adj-yaw);
        yaw=approach(yaw,adj,cfg.slew()*dt);
        if(cfg.range()==360)yaw=wrap(yaw);
        hood=approach(hood,command.hood(),42*dt);
        if(robot==null)speed=approach(speed,command.speed(),360*dt);
        else {
            robot.spin(dt);
            speed=PollenPractice.exitSpeed(robot.measuredTps);
        }
    }
    void collect(Input u){
        if(intakeTimer>0)intakeTimer--;
        double power=robot!=null?robot.roller:(u.held(IN)&&!u.held(REVERSE)?1:0);
        intake=power>0 && load<4;
        if(intakeTimer>0||power<=0)return;
        for(int i=0;i<floor.size();i++){
            Floor p=floor.get(i);
            double dx=p.x-x,dy=p.y-y;
            double f=dx*sn(h)-dy*cs(h),r=dx*cs(h)+dy*sn(h);
            if(f<INTAKE_MIN_IN || f>INTAKE_MAX_IN || abs(r)>INTAKE_HALF_WIDTH_IN)continue;
            if(load>=4){blocked++;intakeTimer=FULL_RETRY_TICKS;announce("Intake full");return;}
            if(intakeRandom.nextDouble()*100<cfg.pickup()*power){
                floor.remove(i);load++;picked++;announce("Collected pollen");
            } else announce("Pickup slipped");
            intakeTimer=PICKUP_RETRY_TICKS;return;
        }
    }
    double[] outlet(){
        double[] route=org.firstinspires.ftc.teamcode.pollen.PollenHiveAnchor.launcher(-y,-x,-toRadians(h));
        return new double[]{-route[1],-route[0]};
    }
    void launch(){
        if(load<=0)throw new IllegalStateException("No ball");
        double k=cfg.scatter()*.01;
        double el=hood+shotRandom.nextGaussian()*k*ELEVATION_SD_DEG;
        double yawWorld=h+yaw+shotRandom.nextGaussian()*k*YAW_SD_DEG;
        double v=speed*(1+shotRandom.nextGaussian()*k*SPEED_SD_FRACTION),vz=v*sn(el);
        // Physics for this tick has finished. The next frame is time zero for the ball.
        int releaseTick=tick+1;
        int checkTick=releaseTick+max(1,(int)ceil(Shot.flightSeconds(vz,cfg.releaseHeight())*HZ));
        double[] outlet=robot==null?new double[]{x,y}:outlet();
        departure=new Ball(outlet[0],outlet[1],vx+v*cs(el)*sn(yawWorld),vy-v*cs(el)*cs(yawWorld),vz,releaseTick,checkTick,face,released+1,h,automatic,cfg.releaseHeight(),feedStart,x,y);
        air.add(departure);
        air.sort(Comparator.comparingDouble(Ball::arrivalTick));
        released++;load--;
        if(robot==null){cooldown=11;speed*=.86;}
        else cooldown=round(cfg.spacingMs()*HZ/1000f);
        announce("Released #"+released);
    }
    void settle(){
        for(var it=air.iterator();it.hasNext();){
            Ball b=it.next();if(tick<b.end)continue;
            it.remove();
            double t=b.flightSeconds(),ex=b.x+b.vx*t,ey=b.y+b.vy*t;
            Shot.Result result=Shot.judge(b,cfg.hiveX(),face,tipping>0);
            arrivals.add(new Arrival(b,result));
            if(result.hit()){
                made++;inside++;announce("Scored pollen");
                if(inside>=need)tip(false);
            }else{
                missed++;announce("Missed cell");
                floor.add(new Floor(clamp(ex,-60,60),clamp(ey+b.face*16,-60,60)));
            }
        }
    }
    String why(){return jammed?"Jam · reverse":pending>0?"Feeding":command.why();}
}
