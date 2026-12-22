package bob;

import static bob.Setup.*;
import static java.lang.Math.*;

/** Immutable departure, then a verdict from the exact tick and order used by World.
 * The alternative translates the same realized flight, including drift and scatter.
 * It never feeds a correction to Brain or changes the tape. Distances in inches.
 */
final class Shot {
    static final double HALF_X=8.4, HALF_Y=5.5, LINE=18;
    static double flightSeconds(double vz,double height){
        double discriminant=vz*vz-2*GRAVITY*(TARGET_Z-height);
        return max(0,(vz+sqrt(max(0,discriminant)))/GRAVITY);
    }
    record Point(double x,double y) {}
    record Result(String reason, Point alternative) {
        boolean hit(){return reason.equals("Scored");}
    }
    static double bound(double heading) {
        return org.firstinspires.ftc.teamcode.pollen.PollenFieldGeometry.END_WALL_INCHES-Drive.extent(heading);
    }
    static Result judge(World.Ball b, double hiveX, int face, boolean tipping) {
        if(tipping)return new Result("Hive tipping",null);
        if(b.face()!=face)return new Result("Cell changed",null);
        double t=b.flightSeconds();
        if(b.vz()<=0 || b.vz()*b.vz()<=2*GRAVITY*(TARGET_Z-b.releaseHeight()))return new Result("Below opening",null);
        double dx=b.vx()*t,dy=b.vy()*t;
        double ex=b.x()+dx,ey=b.y()+dy,ty=CELL_Y*face;
        boolean side=b.y()*face>LINE;
        boolean wide=abs(ex-hiveX)>HALF_X,deep=abs(ey-ty)>HALF_Y;
        if(side&&!wide&&!deep)return new Result("Scored",null);
        String why=!side?"Wrong release side":wide&&deep?"Off both axes":wide?"Wide":
                (ey-ty)*face>0?"Short":"Long";
        // Intersect eligible release centers with the rotated chassis limits and
        // the open release-side half-plane. Stay clear of floating point edges.
        double limit=bound(b.heading());
        double cx=hiveX-dx,cy=ty-dy;
        double offsetX=b.x()-b.chassisX(),offsetY=b.y()-b.chassisY();
        double left=max(offsetX-limit,cx-HALF_X),right=min(offsetX+limit,cx+HALF_X);
        double top=max(offsetY-limit,cy-HALF_Y),bottom=min(offsetY+limit,cy+HALF_Y);
        if(face==1)top=max(top,LINE+1e-6);
        else bottom=min(bottom,-LINE-1e-6);
        if(left>right||top>bottom)return new Result(why,null);
        double x=inset(cx,left,right),y=inset(cy,top,bottom);
        // If the centered shot would overlap an obstacle, try each open side of
        // the footprint. A valid pose says nothing about the path to it.
        for(Point p:new Point[]{new Point(x,y),new Point(x,inset(face==1?bottom:top,top,bottom)),
                new Point(inset(left,left,right),y),new Point(inset(right,left,right),y)}){
            if(Field.clear(p.x-offsetX,p.y-offsetY,b.heading()) &&
               abs(p.x+dx-hiveX)<=HALF_X && abs(p.y+dy-ty)<=HALF_Y)return new Result(why,p);
        }
        return new Result(why,null);
    }
    private static double inset(double v,double a,double b) {
        double pad=min(.05,(b-a)*.5);
        return clamp(v,a+pad,b-pad);
    }
    /** What the browser needs to draw this flight again: release point, velocity and clock. */
    static Json departure(World.Ball b) {
        return new Json()
            .put("id", b.id()).put("start", b.start()).put("end", b.end()).put("face", b.face())
            .put("x", b.x()).put("y", b.y()).put("h", b.heading())
            .put("cx", b.chassisX()).put("cy", b.chassisY())
            .put("vx", b.vx()).put("vy", b.vy()).put("vz", b.vz()).put("auto", b.auto())
            .put("height", b.releaseHeight()).put("flightSeconds", b.flightSeconds())
            .put("gravity", GRAVITY).put("dt", DT)
            .put("feedMs", round2((b.start() - b.feedStart()) * DT * 1000));
    }

    static Json arrival(World.Ball b, Result r) {
        var p = r.alternative();
        return new Json().put("id", b.id()).put("reason", r.reason())
            .put("alt", p == null ? null : Json.numbers(p.x(), p.y()));
    }
}
