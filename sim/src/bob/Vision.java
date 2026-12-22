package bob;

import java.util.*;
import org.firstinspires.ftc.teamcode.pollen.*;
import static org.firstinspires.ftc.teamcode.pollen.IsHiveReadyForShot.*;
import static java.lang.Math.*;
import static bob.Setup.*;

/** Simulated instrument. Truth enters here. Only a delayed frame and the saved odometry
 * at its capture time may travel to Tracker. x right, y toward audience, CW from up. */
final class Vision {
    // Camera assumptions, not measurements. See docs/HANDOFF.md.
    static final int FRAME_EVERY_TICKS=3, MAX_AGE_TICKS=10;
    /** Four tags hang in a row on the outer face of each cell. */
    static final double TAG_SPACING_IN=4, TAG_FACE_Y_IN=12, TAG_NOISE_IN=.32;
    /** Tags leave the picture past these sideways and up-down slopes, and too close to the hive. */
    static final double VIEW_SIDEWAYS=.72, VIEW_VERTICAL=.58, MIN_Y_IN=16, MIN_FORWARD_IN=3;
    private static final double IN_TO_M=.0254;
    static final Mount MOUNT=Mount.from(new PollenHiveSettings.Values(PollenHiveSettings.CAMERA,false));
    record Pose(double x,double y,double h,double vx,double vy,double omega,boolean valid){}
    record Exposure(int tick, Pose pose, double lens, Frame tags, int mask){}
    final ArrayDeque<Exposure> pending=new ArrayDeque<>();
    final Setup cfg;
    final Random camera;
    Vision(Setup cfg){
        this.cfg=cfg;
        camera=new Random(cfg.seed()+223L);
    }
    Exposure sample(int tick,Pose truth,Pose odo,double yaw,int raised,Input input) {
        if(tick%FRAME_EVERY_TICKS==0) {
            int side=truth.y>=0?1:-1;
            double h=truth.h+yaw;
            double dy=side*TAG_FACE_Y_IN-truth.y;
            double height=raised==0?(MOUNT.upIn+MOUNT.downIn)/2:raised==side?MOUNT.upIn:MOUNT.downIn;
            int base=side==1?cfg.first():cfg.second();
            double probability=camera.nextDouble();
            boolean visible=abs(truth.y)>MIN_Y_IN && !input.held(Input.BLIND) && probability>=cfg.loss()/100.0;
            ArrayList<Tag> tags=new ArrayList<>();
            int mask=0;
            for(int i=0;i<4;i++){
                double dx=cfg.hiveX()+side*(i-1.5)*TAG_SPACING_IN-truth.x;
                double right=dx*cs(h)+dy*sn(h);
                double fwd=dx*sn(h)-dy*cs(h);
                if(cfg.robot()){
                    fwd-=PollenConfig.LAUNCHER_FORWARD_OF_CENTER_IN;
                    right+=PollenFieldGeometry.LAUNCHER_LEFT_OF_CENTER_INCHES;
                }
                double up=height-MOUNT.lensHeightIn;
                double z=fwd*cs(MOUNT.tiltUpDeg)+up*sn(MOUNT.tiltUpDeg);
                double down=fwd*sn(MOUNT.tiltUpDeg)-up*cs(MOUNT.tiltUpDeg);
                double noise=camera.nextGaussian()*TAG_NOISE_IN;
                if(!visible || input.held(Input.HALF)&&i<2 || fwd<MIN_FORWARD_IN ||
                   abs(right)>VIEW_SIDEWAYS*z || abs(down)>VIEW_VERTICAL*z) continue;
                tags.add(new Tag(base+i,(right+noise)*IN_TO_M,down*IN_TO_M,z*IN_TO_M));
                mask|=1<<i;
            }
            pending.add(new Exposure(tick,odo,odo.h+yaw,new Frame(tick+1,tags.toArray(new Tag[0])),mask));
        }
        return !pending.isEmpty() && (tick-pending.peek().tick)*1000/HZ>=cfg.latency()?pending.remove():null;
    }

    /** Uses both of PollenBot's height detectors independently. A missing target is never a confirmed tip.
     * Estimate the pivot from tag bearing at capture time. Compare mean-tag bias to ID correction. */
    static final class Tracker {
        final Setup cfg;
        final IsHiveReadyForShot near,far;
        int sign=1,observed,last=-999,mask,cluster,received=-999;
        double px,py,rawBearing,correction;
        boolean locked;
        String state="SEARCH";
        Tracker(Setup c){
            cfg=c;
            px=c.hiveX();
            sign=c.side();
            // PollenBot's sideways gate assumes a forward camera. A moving lab turret
            // aims ahead of the opening, so use the known tag IDs over its full view.
            Mount detector=c.moving()?new Mount(MOUNT.lensHeightIn,MOUNT.tiltUpDeg,
                    MOUNT.sidewaysCorrectionIn,MOUNT.upIn,MOUNT.downIn,MOUNT.bandIn,100):MOUNT;
            near=new IsHiveReadyForShot(detector,c.first());
            far=new IsHiveReadyForShot(detector,c.second());
        }
        void update(int n,Exposure e) {
            if(e!=null){
                double t=e.tick*DT;
                received=n;
                mask=e.mask;
                if(!e.pose.valid || (n-e.tick)>MAX_AGE_TICKS){
                    locked=false; state="STALE"; return;
                }
                near.update(e.tags,t);
                far.update(e.tags,t);
                var b=PollenHiveAim.bearing(e.tags,MOUNT,0,new int[]{cfg.first(),cfg.second()});
                if(b!=null) {
                    int face=b.cluster==cfg.first()?1:-1;
                    cluster=b.cluster;
                    rawBearing=b.degrees;
                    last=e.tick;
                    State seen=(face==1?near:far).state(t);
                    observed=seen==State.UP?face:seen==State.DOWN?-face:0;
                    locked=observed!=0;
                    state=locked?(seen==State.UP?"UP":"DOWN"):"CHECK";
                    if(locked)sign=observed;
                    if(locked && !cfg.robot()) {
                        double off=0;
                        for(int i=0;i<4;i++) if((mask&(1<<i))!=0) off+=face*(i-1.5)*TAG_SPACING_IN;
                        correction=cfg.fixed()?0:off/b.tags;
                        double x=e.pose.x+b.distanceIn*sn(e.lens+b.degrees)-correction;
                        double y=e.pose.y-b.distanceIn*cs(e.lens+b.degrees)-face*TAG_FACE_Y_IN;
                        if(hypot(x-px,y-py)<12){
                            px+=.4*(x-px);py+=.4*(y-py);
                        }else { locked=false; state="OUTLIER"; }
                    }
                }
            }
            if(n-last>MAX_AGE_TICKS){locked=false;state=received>=0&&cfg.latency()>200?"STALE":"SEARCH";mask=0;}
        }
    }
}
