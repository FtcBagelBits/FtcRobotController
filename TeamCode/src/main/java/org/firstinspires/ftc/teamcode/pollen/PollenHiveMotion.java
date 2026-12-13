package org.firstinspires.ftc.teamcode.pollen;

/** Nonblocking measured moves/turns. Strict arrival by default. */
public final class PollenHiveMotion {
    /** Room every turn in place is given (PollenHiveRoute.turnFits), and how close it must end.
     * v62: a turn HOLDS its spot. On 2026-12-11 both v60 primaries slid 1 in off the spot after 43-60
     * of 180 degrees, and the old "Turn drifted" fault ended the auto with no park. Now small drive
     * corrections pull the robot back while it turns; past this distance it stops rotating, drives
     * back to half of it, then goes on turning. Only the turn's time limit can fail it. */
    static final double TURN_DRIFT_IN = 1.0;
    static final double TURN_PROGRESS_DEG = 1;
    static final double RECENTER_PROGRESS_IN = .1, RECENTER_STUCK_S = .3, TURN_ANYWAY_S = 1;
    /** Turn hold: drive power per inch off the spot, its cap, and the distance it ignores. The field
     * drift was about 2 in/s, which needs about 0.04 power, so it should hold within about 1/3 in. */
    static final double HOLD_POWER_PER_IN = .12, HOLD_MAX_POWER = .25, HOLD_DEADBAND_IN = .15;
    private static final double NORMAL_MOVE_TIMEOUT_S = 12;
    private static final double CONTACT_PROGRESS_IN = .15;
    private static final double MAX_TRANSLATION_HEADING_ERROR = Math.toRadians(12);
    /** Flower swings (2026-11-19 traces): the normal slow-down (0.20 x sqrt in) held 1.9-3.5 in
     * swings near 0.3 power whatever the swing power was. These brake later and ramp faster. */
    static final double SWING_SLOWDOWN_PER_SQRT_INCH = .5, SWING_RAMP_PER_SECOND = 4;
    /** Squaring up in place (2026-11-19 primary: stuck 0.44 in from the point, 2.3 deg off, with a
     * 0.03 turn command that never moved it). Turn with at least MIN_TURN_POWER; each SQUARE_RETRY_S
     * without SQUARE_PROGRESS_DEG of progress, turn again SQUARE_POWER_STEP harder, up to
     * SQUARE_MAX_POWER; after SQUARE_GIVE_UP_S keep going with the heading it has. */
    static final double SQUARE_RETRY_S = .5, SQUARE_PROGRESS_DEG = .3, SQUARE_POWER_STEP = .05,
            SQUARE_MAX_POWER = .3, SQUARE_GIVE_UP_S = 3;
    /** v82: on 2026-12-12 three autos stopped .55-.65 in short of a point, commanding too little power to
     * move, and waited out the 12 s limit. This close and still for this long counts as arrived. */
    static final double NEARLY_THERE_IN = 2, NEARLY_THERE_S = 1, STILL_IN = .25, STILL_DEG = 2;
    enum Contact { STRICT, ALLOWED, DRIVE_UNTIL_BLOCKED }
    public static final class Output {
        public double forward,strafe,turn;
        public boolean done,collect,contactLimit;
        public String phase="",fault,detail="";
        /** Turns only: seconds since the heading last got closer to its target (0 on other legs). */
        public double turnStuckSeconds;
    }
    private final PollenHiveRoute.Node[] nodes;
    private final Contact contact;
    private int index;
    private double began,previous=Double.NaN,px,py,ph,progressAt,progressX,progressY,progressH,progressDistance;
    private double moveTimeoutSeconds;
    private boolean newNode=true,recentering;
    private double contactSeconds=PollenOdometryDrive.NO_PROGRESS_SECONDS;
    private double recenterBest,recenterBestAt,turnAnywayUntil;
    private double turnBest,turnBestAt;
    private double stillX,stillY,stillH,stillAt,nearlyThereSeconds=NEARLY_THERE_S;
    private boolean stoppedShort;
    private double squareAt=Double.NaN,squareBest,squareBestAt,squareBoost;
    private String fault,detail="";
    public PollenHiveMotion(PollenHiveRoute.Node[] nodes) { this(nodes,Contact.STRICT); }
    /** Where contact is expected: how long without progress counts as blocked. */
    PollenHiveMotion contactAfter(double seconds) { contactSeconds=seconds; return this; }
    PollenHiveMotion(PollenHiveRoute.Node[] nodes,Contact contact) {
        this.nodes=nodes; this.contact=contact;
    }
    /** Park legs: the points on the way only guide the drive, so wait less at one it cannot quite reach. */
    PollenHiveMotion parking() { nearlyThereSeconds=.4; return this; }
    /** This drive could not finish a move: it stopped within NEARLY_THERE_IN of a point. */
    boolean stoppedShort() { return stoppedShort; }
    /** The legs not yet finished, current leg first; empty once done. */
    PollenHiveRoute.Node[] remaining() { return java.util.Arrays.copyOfRange(nodes,Math.min(index,nodes.length),nodes.length); }
    /** The control loop missed this many seconds (a stall, or no position): do not count them
     * against this leg's time limits. */
    void skip(double seconds) {
        began+=seconds; progressAt+=seconds; turnBestAt+=seconds; stillAt+=seconds; squareAt+=seconds; squareBestAt+=seconds;
        previous=Double.NaN;
    }
    public Output tick(double now,double x,double y,double h) {
        Output o=new Output();
        if(fault!=null) { o.fault=fault; o.detail=detail; return o; }
        if(!Double.isFinite(now)||!Double.isFinite(x)||!Double.isFinite(y)||!Double.isFinite(h)) return fail("Invalid pose/time");
        if(index>=nodes.length) { o.done=true; return o; }
        double dt=now-previous;
        if(Double.isFinite(previous)&&(dt<0||dt>.25)) return fail("Motion loop stalled");
        PollenHiveRoute.Node n=nodes[index]; o.phase=n.name;
        // For a wall drive, node x/y is a unit vector in route coordinates.
        boolean wallDrive=contact==Contact.DRIVE_UNTIL_BLOCKED;
        double distance=Math.hypot(n.x-x,n.y-y), error=PollenOdometryDrive.wrap(h-n.h);
        double travel=wallDrive&&!newNode?(x-progressX)*n.x+(y-progressY)*n.y:0;
        double remaining=wallDrive?-travel:distance;
        if(newNode) {
            moveTimeoutSeconds=NORMAL_MOVE_TIMEOUT_S;
            if(contact==Contact.STRICT && !n.turn && n.seconds==0) {
                // A long park leg at low power can take over 12 s even while making progress.
                moveTimeoutSeconds=Math.max(NORMAL_MOVE_TIMEOUT_S,
                        PollenOdometryDrive.timeoutSeconds(distance*PollenFieldGeometry.INCH_TO_CM,n.power));
            }
            began=progressAt=now; progressX=x; progressY=y; progressH=h;
            turnBest=Double.POSITIVE_INFINITY; turnBestAt=now;
            stillX=x; stillY=y; stillH=h; stillAt=now;
            progressDistance=remaining; newNode=false; recentering=false; turnAnywayUntil=Double.NEGATIVE_INFINITY; squareAt=Double.NaN; squareBoost=0;
        }
        double vx=dt>0?(x-px)/dt:0, vy=dt>0?(y-py)/dt:0;
        double omega=dt>0?PollenOdometryDrive.wrap(h-ph)/dt:Double.POSITIVE_INFINITY;
        previous=now; px=x; py=y; ph=h;
        double elapsed=now-began;
        detail=wallDrive
                ? String.format(java.util.Locale.US,"node=%s travel_in=%.2f target_deg=%.2f heading_error_deg=%.2f node_s=%.3f no_progress_s=%.3f",
                        n.name,travel,Math.toDegrees(n.h),Math.toDegrees(error),elapsed,now-progressAt)
                : String.format(java.util.Locale.US,"node=%s target_in=%.2f/%.2f target_deg=%.2f distance_in=%.2f heading_error_deg=%.2f node_s=%.3f no_progress_s=%.3f",
                        n.name,n.x,n.y,Math.toDegrees(n.h),distance,Math.toDegrees(error),elapsed,now-progressAt);
        o.detail=detail;
        if(n.seconds>0) {
            if(distance>.75||Math.abs(error)>Math.toRadians(3)) return fail("Collection hold pose drift");
            if(elapsed>=n.seconds) return advance(o);
            o.collect=n.collect; return o;
        }
        boolean settled=dt>0&&Math.hypot(vx,vy)<=1.5&&Math.abs(omega)<=Math.toRadians(10);
        double tolerance=n.turn?TURN_DRIFT_IN:PollenOdometryDrive.POSITION_TOLERANCE_IN;
        if(!wallDrive&&distance<=tolerance&&Math.abs(error)<=Math.toRadians(2)&&settled) return advance(o);
        if(n.turn) {
            double timeout=PollenOdometryDrive.turnTimeoutSeconds(180,n.power);
            if(elapsed>timeout) return fail(n.name+" turn timeout");
            // Only a new closest heading counts: a wedged robot swings back and forth (2026-12-12).
            double off=Math.abs(Math.toDegrees(error));
            if(off<turnBest-TURN_PROGRESS_DEG) { turnBest=off; turnBestAt=now; }
            o.turnStuckSeconds=now-turnBestAt;
            // v82: facing the right way but held off the spot: the turn itself is done.
            if(off<=2&&settled&&o.turnStuckSeconds>=nearlyThereSeconds) return advance(o);
            if(distance>TURN_DRIFT_IN&&!recentering&&now>=turnAnywayUntil) { recentering=true; recenterBest=distance; recenterBestAt=now; }
            else if(distance<=TURN_DRIFT_IN/2) recentering=false;
            if(recentering) {
                // v72: the push back can be too weak to move a standing robot. Do not wait for it: turn on,
                // still pushing. On 2026-12-11 the secondary stood 14 deg short of the flower for 4 s.
                if(distance<recenterBest-RECENTER_PROGRESS_IN) { recenterBest=distance; recenterBestAt=now; }
                else if(now-recenterBestAt>RECENTER_STUCK_S) { recentering=false; turnAnywayUntil=now+TURN_ANYWAY_S; }
            }
            if(!recentering&&Math.abs(error)>Math.toRadians(2)) {
                double power=Math.min(PollenOdometryDrive.rampedTurnPower(elapsed,n.power),
                        Math.max(.12,.08*Math.sqrt(Math.abs(Math.toDegrees(error)))));
                o.turn=Math.copySign(power,error);
            }
            if(distance>HOLD_DEADBAND_IN) {
                double power=Math.min(HOLD_MAX_POWER,HOLD_POWER_PER_IN*distance);
                // Standing still, less than this does not move the robot.
                if(o.turn==0) power=Math.max(power,PollenOdometryDrive.MIN_POWER);
                // The robot keeps rotating while the wheels respond: aim the push for where it will face.
                double facing=h+(Double.isFinite(omega)?omega*PollenOdometryDrive.LOOKAHEAD_SECONDS:0);
                double cos=Math.cos(facing), sin=Math.sin(facing), toX=n.x-x, toY=n.y-y;
                o.forward=power*(cos*toX+sin*toY)/distance;
                o.strafe=power*(sin*toX-cos*toY)/distance; // strafe + is RIGHT
            }
            if(recentering) { progressAt=now; progressH=h; }
        } else if(wallDrive) {
            double power=PollenOdometryDrive.rampedPower(elapsed,n.power);
            double cos=Math.cos(h), sin=Math.sin(h);
            o.forward=power*(cos*n.x+sin*n.y);
            o.strafe=power*(sin*n.x-cos*n.y);
        } else {
            if(elapsed>moveTimeoutSeconds) return fail(n.name+" move timeout");
            PollenOdometryDrive.Command c=n.swing
                    ?PollenOdometryDrive.command(n.x,n.y,PollenOdometryDrive.rampedPower(elapsed,n.power,SWING_RAMP_PER_SECOND),
                            x,y,h,vx,vy,SWING_SLOWDOWN_PER_SQRT_INCH)
                    :PollenOdometryDrive.command(n.x,n.y,PollenOdometryDrive.rampedPower(elapsed,n.power),x,y,h,vx,vy);
            o.forward=c.forward; o.strafe=c.strafe;
        }
        if(!n.turn) {
            o.turn=Math.max(-.25,Math.min(.25,error));
            if(Math.abs(error)>MAX_TRANSLATION_HEADING_ERROR) { o.forward=0; o.strafe=0; }
            if(!wallDrive&&distance<=PollenOdometryDrive.POSITION_TOLERANCE_IN
                    &&Math.abs(error)>Math.toRadians(PollenOdometryDrive.HEADING_TOLERANCE_DEG)) {
                // In position but crooked: a proportional turn this small cannot move the robot.
                double degrees=Math.abs(Math.toDegrees(error));
                if(Double.isNaN(squareAt)) { squareAt=squareBestAt=now; squareBest=degrees; squareBoost=0; }
                if(degrees<=squareBest-SQUARE_PROGRESS_DEG) { squareBest=degrees; squareBestAt=now; }
                else if(now-squareBestAt>=SQUARE_RETRY_S) { squareBoost+=SQUARE_POWER_STEP; squareBestAt=now; }
                if(now-squareAt>=SQUARE_GIVE_UP_S) {
                    detail+=String.format(java.util.Locale.US," heading_accepted_deg=%.2f",Math.toDegrees(error));
                    return advance(o);
                }
                double p=PollenOdometryDrive.turnPower(n.h,SQUARE_MAX_POWER,h,omega,1);
                double floor=Math.min(SQUARE_MAX_POWER,PollenOdometryDrive.MIN_TURN_POWER+squareBoost);
                o.turn=p==0?0:Math.copySign(Math.max(Math.abs(p),floor),p);
                detail+=String.format(java.util.Locale.US," squaring_turn=%.2f",o.turn);
                o.detail=detail;
            } else squareAt=Double.NaN;
        }
        if(contact!=Contact.STRICT&&!n.turn) {
            // Check even near the target, where a blocked intake or drainer can still push.
            if(progressDistance-remaining>=CONTACT_PROGRESS_IN) { progressAt=now; progressDistance=remaining; }
            else if(now-progressAt>contactSeconds) {
                double headingTolerance=wallDrive?MAX_TRANSLATION_HEADING_ERROR:Math.toRadians(2);
                if(Math.abs(error)>headingTolerance||(!wallDrive&&!settled)) return fail(n.name+" did not settle");
                if(settled) {
                    o.contactLimit=true;
                    return advance(o);
                }
            }
            o.collect=n.collect;
            return o;
        }
        if(!n.turn) {
            if(Math.hypot(x-stillX,y-stillY)>=STILL_IN||distance>NEARLY_THERE_IN
                    ||Math.abs(PollenOdometryDrive.wrap(h-stillH))>=Math.toRadians(STILL_DEG)) {
                stillX=x; stillY=y; stillH=h; stillAt=now;
            } else if(distance>PollenOdometryDrive.POSITION_TOLERANCE_IN&&now-stillAt>=nearlyThereSeconds) {
                stoppedShort=true;
                detail+=String.format(java.util.Locale.US," stopped_short_in=%.2f",distance);
                o.detail=detail;
                return advance(o);
            }
        }
        // A leg that is still far off its heading only rotates (no translation above): count that as progress.
        double turned=Math.abs(Math.toDegrees(PollenOdometryDrive.wrap(h-progressH)));
        boolean rotating=!n.turn&&Math.abs(error)>MAX_TRANSLATION_HEADING_ERROR;
        double progress=n.turn?turned:Math.hypot(x-progressX,y-progressY);
        boolean commanding=Math.abs(o.forward)+Math.abs(o.strafe)+Math.abs(o.turn)>.01;
        boolean far=n.turn?Math.abs(error)>Math.toRadians(5):distance>2;
        if(progress>=(n.turn?2:.5)||(rotating&&turned>=2)||!commanding||!far) { progressAt=now; progressX=x; progressY=y; progressH=h; }
        else if(now-progressAt>.75) return fail(n.name+" no odometry progress");
        o.collect=n.collect; return o;
    }
    private Output advance(Output o) { index++; newNode=true; o.forward=o.strafe=o.turn=0; o.collect=false; return o; }
    private Output fail(String message) { fault=message; Output o=new Output(); o.fault=message; o.detail=detail; return o; }
}
