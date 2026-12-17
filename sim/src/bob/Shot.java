package bob;

import static bob.Setup.*;
import static java.lang.Math.*;

/** Immutable departure, then a verdict from the exact tick and order used by World.
 * The alternative translates the same realized flight, including drift and scatter.
 * It never feeds a correction to Brain or changes the tape. Distances in inches.
 */
final class Shot {
    static final double HALF_X=8.4, HALF_Y=5.5, MIN_Z=52.5, LINE=18;
    record Point(double x,double y) {}
    record Result(String reason, Point alternative) {
        boolean hit(){return reason.equals("Scored");}
    }
    static double bound(double heading) {
        return 70.585-9*(abs(cs(heading))+abs(sn(heading)));
    }
    static Result judge(World.Ball b, double hiveX, int face, boolean tipping) {
        if(tipping)return new Result("Hive tipping",null);
        if(b.face()!=face)return new Result("Cell changed",null);
        double t=(b.end()-b.start())*DT;
        if(b.z(t)<=MIN_Z)return new Result("Below opening",null);
        double dx=b.vx()*t,dy=b.vy()*t;
        double ex=b.x()+dx,ey=b.y()+dy,ty=15.7*face;
        boolean side=b.y()*face>LINE;
        boolean wide=abs(ex-hiveX)>HALF_X,deep=abs(ey-ty)>HALF_Y;
        if(side&&!wide&&!deep)return new Result("Scored",null);
        String why=!side?"Wrong release side":wide&&deep?"Off both axes":wide?"Wide":
                (ey-ty)*face>0?"Short":"Long";
        // Intersect eligible release centers with the rotated chassis limits and
        // the open release-side half-plane. Stay clear of floating point edges.
        double limit=bound(b.heading());
        double cx=hiveX-dx,cy=ty-dy;
        double left=max(-limit,cx-HALF_X),right=min(limit,cx+HALF_X);
        double top=max(face==1?LINE+1e-6:-limit,cy-HALF_Y);
        double bottom=min(face==-1?-LINE-1e-6:limit,cy+HALF_Y);
        if(left>right||top>bottom)return new Result(why,null);
        double x=inset(cx,left,right),y=inset(cy,top,bottom);
        Point p=abs(x+dx-hiveX)<=HALF_X && abs(y+dy-ty)<=HALF_Y ? new Point(x,y):null;
        return new Result(why,p);
    }
    private static double inset(double v,double a,double b) {
        double pad=min(.05,(b-a)*.5);
        return clamp(v,a+pad,b-pad);
    }
    static String departure(World.Ball b) {
        return "{\"id\":"+b.id()+",\"start\":"+b.start()+",\"end\":"+b.end()+",\"face\":"+b.face()+
            ",\"x\":"+b.x()+",\"y\":"+b.y()+",\"h\":"+b.heading()+",\"vx\":"+b.vx()+
            ",\"vy\":"+b.vy()+",\"vz\":"+b.vz()+",\"auto\":"+b.auto()+
            ",\"height\":"+b.releaseHeight()+",\"gravity\":"+GRAVITY+",\"dt\":"+DT+
            ",\"feedMs\":"+round2((b.start()+1-b.feedStart())*DT*1000)+"}";
    }
    static String arrival(World.Ball b,Result r){
        var p=r.alternative();
        return "{\"id\":"+b.id()+",\"reason\":\""+r.reason()+"\",\"alt\":"+
            (p==null?"null":"["+p.x()+","+p.y()+"]")+"}";
    }
}
