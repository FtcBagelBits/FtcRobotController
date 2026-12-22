package bob;

import static java.lang.Math.*;
import static bob.Setup.*;
import static bob.Input.*;
import static bob.Vision.*;

/** Experimental drill policy, not an FTC OpMode. Inputs deliberately exclude ground truth. */
final class Brain {
    record Feedback(double yaw,double hood,double speed,int count,boolean busy,int remainingTicks){}
    record Command(double turn,double yaw,double hood,double speed,boolean feed,int score,String why,
                   double desired,double range,double time){}
    final Setup cfg;
    final Tracker track;
    double prevX,prevY;
    Brain(Setup cfg){this.cfg=cfg;track=new Tracker(cfg);}

    Command step(int n,Input u,Pose p,Exposure exposure,Feedback f){
        track.update(n,exposure);
        double tx=track.px,ty=track.py+CELL_Y*track.sign;
        // The current tick still moves the robot before a pending release.
        double lag=(f.remainingTicks()>0 ? f.remainingTicks() : cfg.feedTicks())*DT;
        double vx=cfg.moving()?p.vx():0,vy=cfg.moving()?p.vy():0;
        double ax=tx-p.x(),ay=ty-p.y();
        double range=hypot(ax,ay);
        double flight=.56, bearing=0,speed=0,hood=FIXED_HOOD_DEG;
        // Predict release and flight together. All distances are synthetic field inches.
        for(int i=0;i<12;i++) {
            double dx=ax-vx*(flight+lag),dy=ay-vy*(flight+lag);
            double d=hypot(dx,dy);
            bearing=angle(dx,dy);
            hood=cfg.profile()=='D'?clamp(80-.25*d,58,77):FIXED_HOOD_DEG;
            flight=sqrt(max(.015,2*(d*tan(toRadians(hood))-cfg.rise())/GRAVITY));
            speed=d/flight/cs(hood);
        }
        double error=wrap(bearing-p.h());
        double target=wrap(error-(cfg.moving()?p.omega()*lag:0));
        double yaw=cfg.fixed()?0:clamp(target,-cfg.range()/2.,cfg.range()/2.);
        double turn=u.turn();
        boolean auto=u.held(AUTO)&&abs(turn)<.12;
        if(auto&&cfg.fixed()&&p.valid()) turn=clamp(error*.022-p.omega()*.003,-.85,.85);
        double accel=hypot(p.vx()-prevX,p.vy()-prevY)/DT;
        prevX=p.vx(); prevY=p.vy();
        double miss=abs(wrap(target-f.yaw()));
        double motion=hypot(p.vx(),p.vy());
        // An adjustable risk index. This is intentionally not a probability.
        int quality=(int)clamp(round(101-0.115*cfg.scatter()-.32*motion-.05*accel-1.7*miss
                    -abs(f.hood()-hood)*4-.035*cfg.latency()-max(0,range-55)*.35
                    -(Integer.bitCount(track.mask)<3?9:0)),0,100);
        String why=null;
        if(!p.valid()) why="Odometry lost";
        else if(u.held(REVERSE)) why="Reversing";
        else if(f.count()<=0) why="Collect pollen";
        else if(f.busy()) why="Feeder cycling";
        else if((p.y()-track.py)*track.sign<18) why="Cross to raised side";
        else if(abs(target-yaw)>1 && !cfg.fixed()) why="Turret limit";
        else if(!track.locked || track.state.equals("DOWN")) why="Confirm hive";
        // A high arc must be falling when it crosses the opening.
        else if(speed*sn(hood)>=GRAVITY*flight) why="Too close for this hood";
        else if(flight<.29 || speed>265 || range>88) why="Move into range";
        else if(!cfg.moving() && motion>2.5) why="Stop to release";
        else if(abs(p.omega())>30 || accel>180) why="Steady the drive";
        else if(miss>2.5) why="Aligning";
        else if(abs(f.hood()-hood)>.8) why="Hood moving";
        else if(abs(f.speed()-speed)>5) why="Wheel settling";
        else if(quality<cfg.threshold()) why="Below threshold";
        if(!p.valid() || !track.locked || track.sign*(p.y()-track.py)<18)quality=0;
        boolean manual=u.held(FIRE) && p.valid() && !f.busy() && f.count()>0 && !u.held(REVERSE);
        boolean feed=manual || (auto&&why==null);
        if(manual) why="Manual release";
        else if(why==null) why=auto?"Auto release":"Ready";
        return new Command(turn,yaw,hood,clamp(speed,0,265),feed,quality,why,bearing,range,flight);
    }
}
