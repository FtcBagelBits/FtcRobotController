package bob;

import static java.lang.Math.*;
import static bob.Setup.*;
import static org.firstinspires.ftc.teamcode.pollen.PollenFieldGeometry.*;

/** Chassis motion in inches, seconds and clockwise degrees. No Android dependencies. */
final class Drive {
    // Forward and turn are medians of sustained commands normalized to 12 V (Dec 12).
    // Strafe, response times and traction limits are estimates. See sim/calibrate.py.
    static final double FORWARD_IN_S=57.9, STRAFE_IN_S=42, TURN_DEG_S=248.6;
    static final double DRIVE_TAU=.19, BRAKE_TAU=.04, TURN_TAU=.14;
    static final double TRACTION_IN_S2=154, BRAKE_IN_S2=135, TURN_DEG_S2=1850;
    static double extent(double heading){
        return ROBOT_HALF_INCHES*(abs(cs(heading))+abs(sn(heading)));
    }

    static void integrate(World w,double dt,double volts,boolean onField){
        double a=w.wheels[0], b=w.wheels[1], c=w.wheels[2], d=w.wheels[3];
        double scale=volts/(12*4);
        double forward=(a+b+c+d)*scale*FORWARD_IN_S;
        double right=(a-b-c+d)*scale*STRAFE_IN_S;
        double turn=(a-b+c-d)*scale*TURN_DEG_S;
        double nextRate=w.omega+(turn-w.omega)*(1-exp(-dt/TURN_TAU));
        w.omega=approach(w.omega,nextRate,dt*TURN_DEG_S2);
        w.h=wrap(w.h+w.omega*dt);

        // Rotate the requested robot-frame velocity, then limit the vector change
        // as a whole. Rotating the field cannot create extra traction.
        boolean brake=hypot(forward,right)<.01;
        double response=1-exp(-dt/(brake?BRAKE_TAU:DRIVE_TAU));
        double dx=(forward*sn(w.h)+right*cs(w.h)-w.vx)*response;
        double dy=(-forward*cs(w.h)+right*sn(w.h)-w.vy)*response;
        double cap=dt*(brake?BRAKE_IN_S2:TRACTION_IN_S2);
        double fraction=cap/max(cap,hypot(dx,dy));
        w.vx+=dx*fraction;
        w.vy+=dy*fraction;
        double x=w.x+w.vx*dt, y=w.y+w.vy*dt;
        double oldX=w.x,oldY=w.y;
        if(onField)Field.move(w,x,y);
        else {w.x=x;w.y=y;}
        w.distance+=hypot(w.x-oldX,w.y-oldY);
    }

    /** Aggregate held-out errors for calibrate.py. Unknown field alignment means no walls. */
    public static void main(String[] args) throws java.io.IOException {
        var reader=new java.io.BufferedReader(new java.io.InputStreamReader(System.in));
        int[] horizons={1,3,10}, count=new int[3];
        double[] position=new double[3], angle=new double[3];
        World w=null;
        double start=0, last=0, volts=12;
        int next=0;
        for(String line;(line=reader.readLine())!=null;){
            if(line.isBlank()){w=null;continue;}
            String[] row=line.split(" ");
            double time=Double.parseDouble(row[0]);
            double x=-Double.parseDouble(row[2]),y=-Double.parseDouble(row[1]),h=-Double.parseDouble(row[3]);
            if(w==null){
                w=new World(standard('R',1));
                w.x=x;w.y=y;w.h=h;start=time;next=0;
            } else {
                double remaining=time-last;
                while(remaining>1e-9){
                    double dt=min(.005,remaining);
                    integrate(w,dt,volts,false);
                    remaining-=dt;
                }
                if(next<horizons.length && time-start>=horizons[next]){
                    position[next]+=pow(w.x-x,2)+pow(w.y-y,2);
                    angle[next]+=pow(wrap(w.h-h),2);
                    count[next++]++;
                }
            }
            for(int i=0;i<4;i++)w.wheels[i]=Double.parseDouble(row[i+4]);
            volts=clamp(Double.parseDouble(row[8]),9,15);
            last=time;
        }
        for(int i=0;i<horizons.length;i++)if(count[i]>0)
            System.out.printf("%d s  n=%d  RMS position %.2f in  heading %.2f deg%n",
                    horizons[i],count[i],sqrt(position[i]/count[i]),sqrt(angle[i]/count[i]));
    }
}
