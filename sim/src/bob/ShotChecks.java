package bob;

import static bob.Checks.check;
import static bob.Setup.*;
import static java.lang.Math.*;

/** Independent checks against the original v1 predicate, including side and wall constraints. */
final class ShotChecks {
    static void run(){
        var b=new World.Ball(0,50,0,-70,177,0,25,1,1,0,false,16,0);
        check(Shot.judge(b,0,1,false).hit(),"Center entry");
        check(Shot.judge(b,0,1,true).alternative()==null,"No shift while tipping");
        check(Shot.judge(b,0,-1,false).alternative()==null,"Changed cell");
        var low=new World.Ball(0,50,0,-70,130,0,25,1,1,0,false,16,0);
        check(Shot.judge(low,0,1,false).reason().equals("Below opening")&&
              Shot.judge(low,0,1,false).alternative()==null,"Low arc");
        var far=new World.Ball(0,50,300,-70,177,0,25,1,1,45,false,16,0);
        check(Shot.judge(far,0,1,false).alternative()==null,"Wall excludes release");
        var w=new World(standard('C',1));
        w.air.add(new World.Ball(w.cfg.hiveX(),50,0,-70,177,0,25,1,1,0,false,16,0));
        w.air.add(new World.Ball(0,50,90,-70,177,4,25,1,2,30,true,16,0));
        w.tick=25;w.settle();
        check(w.arrivals.size()==2&&w.made==1&&w.missed==1,"Two checks in one tick");
        int trials=0,fixes=0;
        boolean order=true,consistent=true,legal=true;
        for(char p:"ABCD".toCharArray())for(int side:new int[]{1,-1}){
            var c=new Setup(p,side,31452,360,270,80,5,140,100,82,65,1,19,DEFAULT_HEIGHT);
            w=new World(c);
            var driver=new Pilot();
            var active=new java.util.HashSet<Integer>();
            while(w.tick<LIMIT){
                w.step(driver.drive(w));
                if(w.departure!=null){
                    order&=active.add(w.departure.id())&&w.departure.start()+1==w.tick;
                }
                for(var a:w.arrivals){
                    var f=a.ball();
                    trials++;
                    order&=active.remove(f.id())&&f.end()==w.tick;
                    double dt=(f.end()-f.start())*DT;
                    double x=f.x()+f.vx()*dt,y=f.y()+f.vy()*dt;
                    // The last successful arrival can itself start the tip.
                    boolean available=w.tipping==0 || a.result().hit()&&w.notices.contains("Hive tipped");
                    consistent&=a.result().hit()==(available&&w.face==f.face()&&f.y()*w.face>18&&
                        f.z(dt)>52.5&&abs(x-c.hiveX())<=8.4&&abs(y-w.face*15.7)<=5.5);
                    var q=a.result().alternative();
                    if(q!=null){
                        fixes++;
                        double limit=70.585-9*(abs(cs(f.heading()))+abs(sn(f.heading())));
                        legal&=!a.result().hit()&&w.tipping==0&&w.face==f.face()&&f.z(dt)>52.5&&
                            max(abs(q.x()),abs(q.y()))<=limit&&q.y()*w.face>18&&
                            abs(q.x()+f.vx()*dt-c.hiveX())<=8.4&&abs(q.y()+f.vy()*dt-w.face*15.7)<=5.5;
                    }
                }
            }
            order&=active.size()==w.air.size();
        }
        check(order&&trials>100,"Every release resolved once or airborne");
        check(consistent,"Original predicate across alliances and profiles");
        check(legal&&fixes>10,"All suggested translations pass the v1 geometry test");
        System.out.println(trials+" arrivals checked including "+fixes+" alternative releases");
    }
}
