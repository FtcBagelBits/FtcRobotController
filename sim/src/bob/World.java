package bob;

import java.util.*;
import org.firstinspires.ftc.teamcode.pollen.PollenFacing;
import static java.lang.Math.*;
import static bob.Setup.*;
import static bob.Input.*;
import static bob.Vision.*;

/** A two-minute solo drill, with a partner-tip fixture. +X right, +Y down. */
final class World {
    record Floor(double x,double y){}
    record Ball(double x,double y,double vx,double vy,double vz,int start,int end,int face,int id,double heading,boolean auto,
                double releaseHeight,int feedStart){
        double z(double dt){return releaseHeight+vz*dt-GRAVITY*.5*dt*dt;}
    }
    Ball departure;
    record Arrival(Ball ball,Shot.Result result){}
    final List<Arrival> arrivals=new ArrayList<>();
    final Setup cfg;
    final Brain brain;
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
    double[] wheels={0,0,0,0};
    Pose odo;
    Brain.Command command;
    String event="Ready for practice";
    World(Setup c){
        cfg=c;brain=new Brain(c);camera=new Vision(c);
        shotRandom=new Random(c.seed()+13L);intakeRandom=new Random(c.seed()+97L);
        x=cfg.hiveX();y=59;
        // Loose-pollen practice layout, intentionally not a competition starting field.
        for(int side:new int[]{-1,1}){
            for(int j=0;j<4;j++){
                floor.add(new Floor((j*6+31)*cfg.side(),side*46));
                floor.add(new Floor(-(j*6+31)*cfg.side(),side*36));
            }
            floor.add(new Floor(3,side*43));
            floor.add(new Floor(13,side*31));
        }
        odo=pose(true);
        command=brain.step(0,Input.IDLE,odo,null,new Brain.Feedback(0,69,0,4,false));
    }
    Pose pose(boolean valid){return new Pose(x,y,h,vx,vy,omega,valid);}
    void announce(String msg){event=msg;notices.add(msg);events.add(tick+" "+msg);}
    void tip(boolean partner){
        if(tipping>0)return;
        tipping=65;tips++;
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
        if(u.held(REVERSE)&&jammed){jammed=false;announce("Jam cleared");}
        blind=u.held(BLIND);
        double bias=cfg.drift()*distance/100;
        odo=new Pose(x+bias*.7,y-bias*.25,h+bias*.3,vx,vy,omega,!u.held(ODO));
        Exposure e=camera.sample(tick,pose(true),odo,yaw,tipping>0?0:face,u);
        command=brain.step(tick,u,odo,e,new Brain.Feedback(yaw,hood,speed,load,pending>0||cooldown>0||jammed));
        if(!jammed && (command.why().equals("Ready")||command.why().equals("Auto release"))) {
            if(firstReady<0)firstReady=tick;
            readyTicks++;
        }else if(load>0&&u.held(AUTO))waits.merge(command.why(),1,Integer::sum);
        if(load==4)fullTicks++;
        if(cooldown>0)cooldown--;
        if(pending>0 && (jammed || !odo.valid() || u.held(REVERSE) ||
                automatic && (!u.held(AUTO)||abs(u.turn())>=.12||!brain.track.locked||!brain.track.state.equals("UP")))){
            pending=0; announce("Feed cancelled");
        } else if(pending==0 && command.feed()){
            feedStart=tick;
            pending=max(1,round(cfg.feed()/20f));automatic=!u.held(FIRE);
            announce(automatic?"Auto feed":"Manual feed");
        }
        wheels=PollenFacing.mix(u.forward(),u.right(),command.turn());
        if(!odo.valid())Arrays.fill(wheels,0);
        for(int i=0;i<4;i++)physics(.005);
        if(pending>0 && --pending==0)launch();
        collect(u);
        tick++;
        settle();
    }
    void physics(double dt){
        double a=wheels[0],b=wheels[1],c=wheels[2],d=wheels[3];
        double f=(a+b+c+d)*12,r=(a-b-c+d)*10;
        omega=approach(omega,(a-b+c-d)*48,dt*740);
        h=wrap(h+omega*dt);
        vx=approach(vx,f*sn(h)+r*cs(h),dt*154);
        vy=approach(vy,-f*cs(h)+r*sn(h),dt*154);
        double bound=Shot.bound(h);
        double nx=clamp(x+vx*dt,-bound,bound),ny=clamp(y+vy*dt,-bound,bound);
        if(abs(nx)>=bound)vx=0;
        if(abs(ny)>=bound)vy=0;
        distance+=hypot(nx-x,ny-y);
        x=nx;y=ny;
        double adj=command.yaw();
        if(cfg.range()==360)adj=yaw+wrap(adj-yaw);
        yaw=approach(yaw,adj,cfg.slew()*dt);
        if(cfg.range()==360)yaw=wrap(yaw);
        hood=approach(hood,command.hood(),42*dt);
        speed=approach(speed,command.speed(),360*dt);
    }
    void collect(Input u){
        if(intakeTimer>0)intakeTimer--;
        intake=u.held(IN)&&!u.held(REVERSE)&&load<4;
        if(intakeTimer>0||!u.held(IN)||u.held(REVERSE))return;
        for(int i=0;i<floor.size();i++){
            Floor p=floor.get(i);
            double dx=p.x-x,dy=p.y-y;
            double f=dx*sn(h)-dy*cs(h),r=dx*cs(h)+dy*sn(h);
            if(f<5 || f>11 || abs(r)>8)continue;
            if(load>=4){blocked++;intakeTimer=18;announce("Intake full");return;}
            if(intakeRandom.nextDouble()*100<cfg.pickup()){
                floor.remove(i);load++;picked++;announce("Collected pollen");
            } else announce("Pickup slipped");
            intakeTimer=14;return;
        }
    }
    void launch(){
        if(load<=0)throw new IllegalStateException("No ball");
        double k=cfg.scatter()*.01;
        double el=hood+shotRandom.nextGaussian()*k*.85;
        double yawWorld=h+yaw+shotRandom.nextGaussian()*k*1.7;
        double v=speed*(1+shotRandom.nextGaussian()*k*.023),vz=v*sn(el);
        double t=(vz+sqrt(max(0,vz*vz-2*GRAVITY*cfg.rise())))/GRAVITY;
        departure=new Ball(x,y,vx+v*cs(el)*sn(yawWorld),vy-v*cs(el)*cs(yawWorld),vz,tick,tick+max(1,(int)round(t*HZ)),face,released+1,h,automatic,cfg.releaseHeight(),feedStart);
        air.add(departure);
        released++;load--;cooldown=11;speed*=.86;announce("Released #"+released);
    }
    void settle(){
        for(var it=air.iterator();it.hasNext();){
            Ball b=it.next();if(tick<b.end)continue;
            it.remove();
            double t=(tick-b.start)*DT,ex=b.x+b.vx*t,ey=b.y+b.vy*t;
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
