package bob;

import static bob.Setup.*;
import static bob.Input.*;
import static java.lang.Math.*;

/** A scripted driver for repeatable drills. Like a human, it sees loose balls and hive
 * orientation. It issues only gamepad inputs. The robot policy never receives those facts. */
final class Pilot {
    private int wasFace,pass=1;
    private World.Floor chosen;
    Input drive(World w){
        int face=w.face;
        if(face!=wasFace){wasFace=face;pass=1;chosen=null;}
        boolean carry=w.load>0;
        double hx=w.cfg.hiveX(),dx,dy;
        if(carry){
            // Cross laterally while lining up, then slow down. The same script drives A-D.
            double lane=w.cfg.side()*pass;
            if(abs(w.x-hx-19*lane)<2)pass=-pass;
            dx=hx+19*lane-w.x;dy=face*55-w.y;
            boolean onLane=abs(dy)<4;
            if(onLane&&!w.cfg.moving())dx=0;
            double heading=w.cfg.fixed()?angle(hx-w.x,face*15.7-w.y):(face==1?0:180);
            double err=wrap(heading-w.h);
            double gain=onLane?.36:.84;
            double norm=max(11,hypot(dx,dy));
            double tx=dx*gain/norm,ty=dy*gain/norm;
            return new Input(tx*sn(w.h)-ty*cs(w.h),tx*cs(w.h)+ty*sn(w.h),
                w.cfg.fixed()?0:clamp(err*.02,-.85,.85),AUTO);
        }
        if(chosen==null||!w.floor.contains(chosen)){
            chosen=null;
            double best=1e9;
            for(var p:w.floor){
                double d=hypot(p.x()-w.x,p.y()-w.y)+(p.y()*face<0?22:0);
                if(d<best){chosen=p;best=d;}
            }
        }
        if(chosen==null)return Input.IDLE;
        dx=chosen.x()-w.x;dy=chosen.y()-w.y;
        double err=wrap(angle(dx,dy)-w.h),d=hypot(dx,dy);
        return new Input(abs(err)>22?0:clamp((d-8)*.067,-.42,.9),0,
                clamp(err*.016-w.omega*.002,-.9,.9),IN);
    }
}
