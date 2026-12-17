package bob;

import static java.lang.Math.*;

/** Every tuneable value is an assumption for this drill. No robot settings are written. */
record Setup(char profile, int side, int seed, int range, int slew, int latency, int loss,
             int feed, int scatter, int pickup, int threshold, int drift, int partner, double releaseHeight) {
    static final int HZ=50, LIMIT=120*HZ;
    static final double DT=1.0/HZ;
    static final String BUILD="bob-lab-1.3";
    // V4 estimate pending measurement of the ball center at separation.
    static final double DEFAULT_HEIGHT=12.0, TARGET_Z=55.0, GRAVITY=386.1;
    double rise(){return TARGET_Z-releaseHeight;}
    static Setup standard(char profile,int seed) {
        return new Setup(profile,1,seed,360,270,80,5,140,100,82,65,1,0,DEFAULT_HEIGHT);
    }
    Setup {
        if ("ABCD".indexOf(profile)<0 || abs((long)side)!=1 || seed<0 || range<60 || range>360
            || slew<45 || slew>720 || latency<0 || latency>500 || loss<0 || loss>100
            || feed<20 || feed>600 || scatter<0 || scatter>400 || pickup<0 || pickup>100
            || threshold<0 || threshold>100 || drift<0 || drift>10 || partner<0 || partner>90
            || !Double.isFinite(releaseHeight) || releaseHeight<4 || releaseHeight>24)
            throw new IllegalArgumentException("Check profile values");
    }
    static Setup parse(String line) {
        String[] a=line.strip().split(",");
        if((a.length!=13 && a.length!=14) || a[0].length()!=1) throw new IllegalArgumentException("Expected a Bob profile");
        int[] v=new int[13];
        for(int i=1;i<13;i++) v[i]=Integer.parseInt(a[i]);
        return new Setup(a[0].charAt(0),v[1],v[2],v[3],v[4],v[5],v[6],v[7],v[8],v[9],v[10],v[11],v[12],
                         a.length==14?Double.parseDouble(a[13]):DEFAULT_HEIGHT);
    }
    String line() {
        return String.join(",",String.valueOf(profile),""+side,""+seed,""+range,""+slew,""+latency,""+loss,
                           ""+feed,""+scatter,""+pickup,""+threshold,""+drift,""+partner,""+releaseHeight);
    }
    Setup variant(char p,int s) {return new Setup(p,side,s,range,slew,latency,loss,feed,scatter,pickup,threshold,drift,partner,releaseHeight);}
    boolean fixed(){return profile=='A';}
    boolean moving(){return profile=='C'||profile=='D';}
    int first(){return side==1?34:42;}
    int second(){return side==1?30:38;}
    double hiveX(){return -12.742*side;}
    static double clamp(double x,double lo,double hi){return min(hi,max(lo,x));}
    static double wrap(double a){return a-360*floor((a+180)/360);}
    static double approach(double x,double goal,double limit){return x+clamp(goal-x,-limit,limit);}
    static double sn(double d){return sin(toRadians(d));}
    static double cs(double d){return cos(toRadians(d));}
    static double angle(double x,double y){return toDegrees(atan2(x,-y));}
    static double round2(double v){return round(v*100)/100.0;}
}
