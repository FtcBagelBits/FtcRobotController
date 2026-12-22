package bob;

import static java.lang.Math.*;
import org.firstinspires.ftc.teamcode.pollen.IsHiveReadyForShot;
import org.firstinspires.ftc.teamcode.pollen.PollenAlliance;
import static org.firstinspires.ftc.teamcode.pollen.PollenFieldGeometry.*;

/** Every tuneable value is an assumption for this drill. No robot settings are written. */
record Setup(char profile, int side, int seed, int range, int slew, int latency, int loss,
             int feed, int scatter, int pickup, int threshold, int drift, int partner, double releaseHeight,
             double volts, int spacingMs) {
    static final int HZ=50, LIMIT=120*HZ;
    static final double DT=1.0/HZ;
    static final String BUILD="bob-lab-1.5";
    // V4 estimate pending measurement of the ball center at separation.
    static final double DEFAULT_HEIGHT=12.0, TARGET_Z=55.0, GRAVITY=386.1;
    /** PollenBot's hood does not move. Profile D varies its own. */
    static final double FIXED_HOOD_DEG=69;
    static final double CELL_Y=HIVE_OPENING_Z_INCHES;
    int feedTicks(){return max(1,round(feed()*HZ/1000f));}
    double rise(){return TARGET_Z-releaseHeight;}
    static Setup standard(char profile,int seed) {
        return new Setup(profile,1,seed,360,270,80,5,140,100,82,65,1,0,DEFAULT_HEIGHT,12,650);
    }
    Setup {
        if ("RABCD".indexOf(profile)<0 || abs((long)side)!=1 || seed<0 || range<60 || range>360
            || slew<45 || slew>720 || latency<0 || latency>500 || loss<0 || loss>100
            || feed<20 || feed>600 || scatter<0 || scatter>400 || pickup<0 || pickup>100
            || threshold<0 || threshold>100 || drift<0 || drift>10 || partner<0 || partner>90
            || !Double.isFinite(releaseHeight) || releaseHeight<4 || releaseHeight>24 || !Double.isFinite(volts) || volts<9 || volts>15 || spacingMs<20 || spacingMs>3000)
            throw new IllegalArgumentException("Check profile values");
    }
    static Setup parse(String line) {
        String[] a=line.strip().split(",");
        if((a.length!=13 && a.length!=14 && a.length!=16) || a[0].length()!=1) throw new IllegalArgumentException("Expected a Bob profile");
        int[] v=new int[13];
        for(int i=1;i<13;i++) v[i]=Integer.parseInt(a[i]);
        return new Setup(a[0].charAt(0),v[1],v[2],v[3],v[4],v[5],v[6],v[7],v[8],v[9],v[10],v[11],v[12],
                         a.length>=14?Double.parseDouble(a[13]):DEFAULT_HEIGHT,
                         a.length==16?Double.parseDouble(a[14]):12,a.length==16?Integer.parseInt(a[15]):650);
    }
    String line() {
        return String.join(",",String.valueOf(profile),""+side,""+seed,""+range,""+slew,""+latency,""+loss,
                           ""+feed,""+scatter,""+pickup,""+threshold,""+drift,""+partner,""+releaseHeight,""+volts,""+spacingMs);
    }
    Setup variant(char p,int s) {return new Setup(p,side,s,range,slew,latency,loss,feed,scatter,pickup,threshold,drift,partner,releaseHeight,volts,spacingMs);}
    boolean robot(){return profile=='R';}
    boolean fixed(){return robot() || profile=='A';}
    boolean moving(){return profile=='C'||profile=='D';}
    int alliance(){return side==1?PollenAlliance.RED:PollenAlliance.BLUE;}
    int first(){return IsHiveReadyForShot.allowedCells(side<0,alliance())[0];} // audience
    int second(){return IsHiveReadyForShot.allowedCells(side>0,alliance())[0];} // scoring
    double startHeading(){return side==1?0:-180;}
    double startX(){return PRIMARY_START_X_INCHES*side;}
    double hiveX(){return RED_HIVE_X_INCHES*side;}
    static double clamp(double x,double lo,double hi){return min(hi,max(lo,x));}
    static double wrap(double a){return a-360*floor((a+180)/360);}
    static double approach(double x,double goal,double limit){return x+clamp(goal-x,-limit,limit);}
    static double sn(double d){return sin(toRadians(d));}
    static double cs(double d){return cos(toRadians(d));}
    static double angle(double x,double y){return toDegrees(atan2(x,-y));}
    static double round2(double v){return round(v*100)/100.0;}
}
