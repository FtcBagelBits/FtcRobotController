package bob;

import static bob.Checks.check;
import static bob.Setup.*;
import static java.lang.Math.*;

/** Check analytic trajectories, timing and release positions independently of the pilot. */
final class ShotChecks {
    static void run(){
        knownTrajectories();
        var b=new World.Ball(0,50,0,-61,185,0,28,1,1,0,false,12,0,0,50);
        check(Shot.judge(b,0,1,false).hit(),"Center entry");
        check(Shot.judge(b,0,1,true).alternative()==null,"No shift while tipping");
        check(Shot.judge(b,0,-1,false).alternative()==null,"Changed cell");
        var low=new World.Ball(0,50,0,-70,130,0,25,1,1,0,false,12,0,0,50);
        check(Shot.judge(low,0,1,false).reason().equals("Below opening")&&
              Shot.judge(low,0,1,false).alternative()==null,"Low arc");
        var far=new World.Ball(0,50,300,-61,185,0,28,1,1,45,false,12,0,0,50);
        check(Shot.judge(far,0,1,false).alternative()==null,"Wall excludes release");
        var w=new World(standard('C',1));
        w.air.add(new World.Ball(w.cfg.hiveX(),50,0,-61,185,0,28,1,1,0,false,12,0,w.cfg.hiveX(),50));
        w.air.add(new World.Ball(0,50,90,-61,185,0,28,1,2,30,true,12,0,0,50));
        w.tick=28;w.settle();
        check(w.arrivals.size()==2&&w.made==1&&w.missed==1,"Two checks in one tick");
        int trials=0,fixes=0;
        boolean order=true,consistent=true,legal=true;
        for(char p:"RABCD".toCharArray())for(int side:new int[]{1,-1}){
            var c=new Setup(p,side,31452,360,270,80,5,140,100,82,65,1,19,DEFAULT_HEIGHT,12,650,DRILL);
            w=new World(c);
            var driver=new Pilot();
            var active=new java.util.HashSet<Integer>();
            while(w.tick<w.cfg.limit()){
                w.step(driver.drive(w));
                if(w.departure!=null){
                    order&=active.add(w.departure.id())&&w.departure.start()==w.tick;
                }
                for(var a:w.arrivals){
                    var f=a.ball();
                    trials++;
                    order&=active.remove(f.id())&&f.end()==w.tick;
                    double dt=f.flightSeconds();
                    double untilCheck=(f.end()-f.start())*DT;
                    order &= dt<=untilCheck+1e-9 && dt>untilCheck-DT-1e-9;
                    if(a.result().hit()) consistent &= abs(f.z(dt)-55)<1e-7 && f.vz()-GRAVITY*dt<0;
                    double x=f.x()+f.vx()*dt,y=f.y()+f.vy()*dt;
                    // The last successful arrival can itself start the tip.
                    boolean available=w.tipping==0 || a.result().hit()&&w.notices.contains("Hive tipped");
                    consistent&=a.result().hit()==(available&&w.face==f.face()&&f.y()*w.face>18&&
                        f.z(dt)>=55-1e-8&&abs(x-c.hiveX())<=8.4&&abs(y-w.face*15.7)<=5.5);
                    var q=a.result().alternative();
                    if(q!=null){
                        fixes++;
                        double limit=70.585-9*(abs(cs(f.heading()))+abs(sn(f.heading())));
                        double robotX=q.x()+f.chassisX()-f.x(),robotY=q.y()+f.chassisY()-f.y();
                        legal&=!a.result().hit()&&w.tipping==0&&w.face==f.face()&&f.z(dt)>=55-1e-8&&
                            max(abs(robotX),abs(robotY))<=limit&&q.y()*w.face>18&&
                            Field.clear(robotX,robotY,f.heading())&&
                            abs(q.x()+f.vx()*dt-c.hiveX())<=8.4&&abs(q.y()+f.vy()*dt-w.face*15.7)<=5.5;
                    }
                }
            }
            order&=active.size()==w.air.size();
        }
        check(order&&trials>100,"Every release resolved once or airborne");
        check(consistent,"Descending entries across alliances and profiles");
        check(legal&&fixes>10,"All suggested translations pass the geometry test");
        System.out.println(trials+" arrivals checked including "+fixes+" alternative releases");
    }

    private static void knownTrajectories(){
        // Construct a flight backwards from a known, non-integral arrival time.
        double seconds=.553;
        double vz=(55-12)/seconds+386.1*seconds/2;
        var edge=new World.Ball(0,50,8.39/seconds,-34.3/seconds,vz,0,28,1,1,0,false,12,0,0,50);
        check(abs(edge.flightSeconds()-seconds)<1e-10 && Shot.judge(edge,0,1,false).hit(),
              "Judge before the rounded frame moves the ball outside the opening");
        for(int y:new int[]{40,43,46,51,55,59}){
            var w=new World(Setup.parse("B,1,7,360,270,80,0,140,0,82,0,0,0,12.0"));
            w.y=y;
            for(int i=0;i<130 && w.made+w.missed==0;i++)Checks.drive(w,1,Input.AUTO);
            if(y<=46)check(w.released==0 && w.why().contains("Too close"),"Reject rising shot y="+y);
            else check(w.made==1,"Stationary descending shot y="+y);
        }
        for(int feed:new int[]{20,130,140,300,320}){
            var w=new World(Setup.parse("C,1,7,360,270,80,0,"+feed+",0,82,0,0,0,12.0"));
            w.x=-50;w.y=50;
            for(int i=0;i<150 && w.made+w.missed<3;i++){
                w.step(new Input(0,1,0,Input.AUTO));
                if(w.departure!=null){
                    var b=w.departure;
                    check(b.start()==w.tick && b.start()-b.feedStart()==round(feed/20f),
                          "Release begins at frame time zero");
                    check(abs(b.x()+b.vx()*b.flightSeconds()-w.cfg.hiveX())<2.0,
                          "Moving lead at "+feed+" ms, tick "+w.tick);
                }
            }
            check(w.made>=1 && w.missed==0,"Moving shot accuracy at "+feed+" ms");
        }
    }
}
