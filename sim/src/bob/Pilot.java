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
        if(w.inAuto() || w.robot!=null && w.robot.circle.active())return Input.IDLE;
        // Go around the hives. Cross only in the outside lane, then turn back in.
        double laneX=copySign(44,abs(w.x)>2?w.x:hx);
        if(w.y*face<37 && (carry || w.y*face<0)){
            double targetY=abs(w.x)<38 && w.y*face<0 ? -face*42 : face*44;
            return toward(w,laneX,targetY);
        }
        if(carry){
            // Cross laterally while lining up, then slow down. The same script drives A-D.
            double lane=w.cfg.side()*pass;
            if(abs(w.x-hx-19*lane)<2)pass=-pass;
            dx=hx+19*lane-w.x;dy=face*(w.robot!=null?52:55)-w.y;
            boolean onLane=abs(dy)<4;
            if(onLane&&!w.cfg.moving())dx=0;
            double heading=w.cfg.fixed()?angle(hx-w.x,face*CELL_Y-w.y):(face==1?0:180);
            double err=wrap(heading-w.h);
            if(w.robot!=null){
                double stagingX=hx+copySign(29,w.x-hx);
                if(abs(w.y-face*52)>1.5 || abs(w.x-stagingX)>1.5)
                    return toward(w,stagingX,face*52);
                if(onLane && abs(err)<6 && hypot(w.vx,w.vy)<3 && w.brain.track.locked){
                    return new Input(0,0,0,w.tick%10==0 ? AUTO : 0);
                }
                return new Input(onLane?0:clamp(-dy*cs(w.h)*.055,-.7,.7),
                        onLane?0:clamp(dy*sn(w.h)*.055,-.7,.7),clamp(err*.012,-.65,.65),0);
            }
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
                if(p.y()*face<25 && abs(p.x())<40)continue;
                double d=hypot(p.x()-w.x,p.y()-w.y);
                if(d<best){chosen=p;best=d;}
            }
        }
        if(chosen==null)return Input.IDLE;
        dx=chosen.x()-w.x;dy=chosen.y()-w.y;
        double err=wrap(angle(dx,dy)-w.h),d=hypot(dx,dy);
        return new Input(abs(err)>22?0:clamp((d-8)*.067,-.42,.9),0,
                clamp(err*.016-w.omega*.002,-.9,.9),IN);
    }

    private Input toward(World w,double x,double y){
        double dx=x-w.x,dy=y-w.y;
        double k=.8/max(14,hypot(dx,dy));
        return new Input(k*(dx*sn(w.h)-dy*cs(w.h)),k*(dx*cs(w.h)+dy*sn(w.h)),0,0);
    }
}
