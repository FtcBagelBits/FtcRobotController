package org.firstinspires.ftc.teamcode.pollen;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/** Garden route derived from docs/POLLEN_FIELD_LAYOUT.md, red primary start; blue rotates 180 deg.
 * Route coordinates remain x toward hive, y left, h CCW from START, although front faces the wall.
 * Points are robot centers. 18x18 footprint; the mounted intake must fit that footprint.
 * The numbers and their defaults live in PollenHiveSettings.ROUTE; v[i] is row i of that table.
 */
public final class PollenHiveRoute {
    public final PollenHiveSettings.Values values;
    public final double[] v;
    public final boolean secondary;
    /** MAKE ROOM secondary (Play 2): after the shot, wait in the far corner, then park late. */
    public final boolean makeRoom;
    /** Rows used only by the make-room secondary (indices into v[]). */
    public static final int ROOM_FORWARD=28, ROOM_LEFT=29;
    private static final double PARK_SETTLE_PER_LEG = .4;
    private static final int COLLECTION_ENTRY_FORWARD=31, COLLECTION_ENTRY_LEFT=32;
    private static final int MATCH_TRAVEL_POWER=33;
    private static final int MATCH_FIRST_FEED=34, MATCH_SECOND_FEED=35;
    private static final int MATCH_GARDEN_PASSES=36, MATCH_FLOWER_SHAKES=37, MATCH_FLOWER_CLEANUP=38;
    private static final int MATCH_PARK_SECONDS=40;
    private static final int PARK_MARGIN=41;
    private static final int CLEAR_OUT=42, FEED_PAUSE_PCT=43;
    /** Beta Primary Shooter - Fast: its own defaults (FAST_DEFAULTS) and one return nudge. */
    public final boolean fast;
    /** Fast mode defaults, from the 2026-11-18 traces (docs/research/cycle-time.md): enter the
     * garden 8 in off the end wall and about 3 in short of the side wall instead of 13.4 in and 6.5 in,
     * so the slow contact passes are short; feeds of 2.5 s, since the last launcher dip came by
     * 2.2 s in every 3 s volley and the clear-out catches stragglers. */
    private static final String[][] FAST_DEFAULTS={
        {"collectionEntryForward","20.32"},{"collectionEntryLeft","116"},
        {"matchFirstFeed","2.5"},{"matchSecondFeed","2.5"}};
    private static final String COLLECTION_PREFIX="collection.";
    /** v74, angled primary only: where and how it picks up.
     * ANGLED_GARDEN goes into the garden turned, so the frame corner next to the side wall trails.
     * SIDE_FLOWER drains the flower on our side wall instead, with the secondary's flower moves. */
    public enum Pickup { STANDARD, ANGLED_GARDEN, SIDE_FLOWER }
    public final Pickup pickup;
    static final double SIDE_FLOWER_PARK_CLOSER_CM=3*PollenFieldGeometry.INCH_TO_CM;
    /** Picks up from a flower (the drainer) rather than the garden. */
    public final boolean flower;
    /** Side flower: robot center this far from the side wall when the drainer comes down, the same
     * distance the secondary uses from its wall (9 in + 41.58 cm). */
    private static final double SIDE_FLOWER_STANDOFF_CM=PollenFieldGeometry.ROBOT_HALF_INCHES*PollenFieldGeometry.INCH_TO_CM+41.58;
    /** Entry rows for the side flower: cm forward of the start, and cm left of the hive's center. */
    static final double SIDE_FLOWER_FORWARD_CM=(PollenFieldGeometry.END_WALL_INCHES-PollenFieldGeometry.ROBOT_HALF_INCHES
            -PollenFieldGeometry.SIDE_FLOWER_Z_INCHES)*PollenFieldGeometry.INCH_TO_CM;
    static final double SIDE_FLOWER_LEFT_CM=(PollenFieldGeometry.END_WALL_INCHES+PollenFieldGeometry.RED_HIVE_X_INCHES)
            *PollenFieldGeometry.INCH_TO_CM-SIDE_FLOWER_STANDOFF_CM;
    /** Beta Primary Shooter - Angled Left: shoot both volleys from a spot left of the cell (toward
     * the garden) and off the wall, turned to aim at the cell. Its own rows, after the garden rows. */
    public final boolean angled;
    static final String SHOT_LEFT="shotLeftIn", SHOT_AWAY="shotAwayIn", AIM_LEFT="aimTargetLeftIn";
    private static final PollenHiveSettings.Row[] ANGLED_ROWS={
        // Left of the START (negative = right). Primary 8 in toward the garden; secondary (v41) 10.5 in
        // right, toward the flower side: about 8 in right of the cell's middle, mirroring the primary.
        // v43 primary: 10.5 in left of the new start (1 in from the seam) = the old spot, 8 in left of the hive center.
        new PollenHiveSettings.Row(SHOT_LEFT,"Angled shot spot left in (- = right)",10.5,-10.5,.5,-24,24),
        new PollenHiveSettings.Row(SHOT_AWAY,"Angled shot spot away from wall in",8,8,.5,3,24),
        // v37: aim this far LEFT of our cell's middle (negative = right); default 2 in right.
        new PollenHiveSettings.Row(AIM_LEFT,"Aim target in left of center",PollenConfig.AIM_TARGET_LEFT_IN,
                PollenConfig.AIM_TARGET_LEFT_IN,PollenConfig.AIM_TARGET_STEP_IN,-PollenConfig.AIM_TARGET_MAX_IN,PollenConfig.AIM_TARGET_MAX_IN)};
    /** v43: primary placement, an INIT row for every primary hive mode (not the secondary). The
     * robot's midline-side edge this far from the center seam; 1 in puts the launcher on the hive's
     * center (3.74 in = the robot's center on it, the pre-v43 start). The route rows below keep
     * their field positions: their LEFT values are measured from a hive-centered start and
     * hiveLeftCm() is added when the nodes are built (PARK CLEAR, which only backs off the wall,
     * is not shifted). */
    static final String START_GAP="startGapIn", PARK_INTAKE="parkIntake";
    /** v84, primary only: 1 = on the way to park run the intake backwards and the agitator gently forwards. */
    private static final PollenHiveSettings.Row PARK_INTAKE_ROW=new PollenHiveSettings.Row(PARK_INTAKE,
            "Reverse intake while parking",1,1,1,0,1);
    boolean parkIntake() { return !secondary&&values.get(PARK_INTAKE)!=0; }
    private static final PollenHiveSettings.Row START_GAP_ROW=new PollenHiveSettings.Row(START_GAP,
            "Start gap to center seam in",PollenFieldGeometry.PRIMARY_MIDLINE_GAP_INCHES,
            PollenFieldGeometry.PRIMARY_MIDLINE_GAP_INCHES,.25,0,8);
    /** Our cell's middle, cm LEFT of the start (0 for the secondary: its rows are its own). */
    double hiveLeftCm() {
        return secondary?0:PollenFieldGeometry.hiveLeftOfPrimaryStartInches(values.get(START_GAP))*PollenFieldGeometry.INCH_TO_CM;
    }
    /** Launcher speed control for this run (INIT rows, v70). */
    double launcherP() { return values.get("launcherP"); }
    double launcherF() { return values.get("launcherF"); }
    /** Robot-center field X (red, inches) at the start. */
    double startXInches() {
        return secondary?PollenFieldGeometry.SUPPORT_START_X_INCHES:PollenFieldGeometry.primaryStartXInches(values.get(START_GAP));
    }
    private double shotX,shotY,shotH;
    public PollenHiveRoute(boolean secondary) { this(secondary,false); }
    public PollenHiveRoute(boolean secondary,boolean makeRoom) { this(secondary,makeRoom,false); }
    public PollenHiveRoute(boolean secondary,boolean makeRoom,boolean fast) { this(secondary,makeRoom,fast,false); }
    public PollenHiveRoute(boolean secondary,boolean makeRoom,boolean fast,boolean angled) {
        this(secondary,makeRoom,fast,angled,Pickup.STANDARD);
    }
    public PollenHiveRoute(boolean secondary,boolean makeRoom,boolean fast,boolean angled,Pickup pickup) {
        if(pickup!=Pickup.STANDARD&&(secondary||!angled)) throw new IllegalArgumentException("This pickup is for the angled primary");
        if(makeRoom&&!secondary) throw new IllegalArgumentException("Make room is a secondary mode");
        if(fast&&secondary) throw new IllegalArgumentException("Fast mode is a primary mode");
        if(angled&&(makeRoom||fast)) throw new IllegalArgumentException("Angled is its own mode (primary or secondary)");
        this.secondary=secondary; this.makeRoom=makeRoom; this.fast=fast; this.angled=angled;
        this.pickup=pickup; this.flower=secondary||pickup==Pickup.SIDE_FLOWER;
        List<PollenHiveSettings.Row> rows=new ArrayList<>(Arrays.asList(PollenHiveSettings.ROUTE));
        // Make Room shares the straight secondary file. Preserve its idle row on save.
        rows.add(new PollenHiveSettings.Row("parkIdleAt","Park by (idle) s",27,27,.5,20,30));
        if(!makeRoom) {
            // Arrival times from START. Keep the old margin slot and every other fixed index.
            rows.set(PARK_MARGIN,new PollenHiveSettings.Row("parkActiveAt","Park by (working) s",29,29,.5,20,30));
            // Angled skips legs on the way to park. Starting estimates from the desktop
            // model only. Re-time from the first PARK command through the settled stop.
            rows.set(MATCH_PARK_SECONDS,new PollenHiveSettings.Row("matchParkSeconds","Park drive estimate s",
                    angled?4.1:5.46,angled?2.0:3.47,.1,.5,20));
        }
        if(fast) for(String[] d:FAST_DEFAULTS) for(int i=0;i<rows.size();i++) {
            PollenHiveSettings.Row r=rows.get(i);
            if(r.key.equals(d[0])) rows.set(i,new PollenHiveSettings.Row(r.key,r.label,
                    Double.parseDouble(d[1]),r.secondary,r.step,r.min,r.max));
        }
        if(pickup==Pickup.SIDE_FLOWER) {
            rows.set(COLLECTION_ENTRY_FORWARD,new PollenHiveSettings.Row("collectionEntryForward","Side flower lineup forward cm",
                    SIDE_FLOWER_FORWARD_CM,SIDE_FLOWER_FORWARD_CM,1,75,115));
            rows.set(COLLECTION_ENTRY_LEFT,new PollenHiveSettings.Row("collectionEntryLeft","Side flower lineup left cm",
                    SIDE_FLOWER_LEFT_CM,SIDE_FLOWER_LEFT_CM,1,60,95));
            // v78: this mode only, park 3 in closer to the side wall (drive team, 2026-12-12).
            for(int i=0;i<rows.size();i++) {
                PollenHiveSettings.Row r=rows.get(i);
                if(r.key.equals("park3Left")) rows.set(i,new PollenHiveSettings.Row(r.key,r.label,
                        r.primary+SIDE_FLOWER_PARK_CLOSER_CM,r.secondary,r.step,r.min,r.max));
            }
        }
        for(PollenHiveSettings.Row row:PollenCollectionSequence.rows(collectionKind())) {
            // Existing beta cycle rows already tune these counts and preserve saved settings.
            if(row.key.equals("repeats")||row.key.equals("shakes")) continue;
            rows.add(new PollenHiveSettings.Row(COLLECTION_PREFIX+row.key,row.label,
                    row.primary,row.secondary,row.step,row.min,row.max));
        }
        if(!secondary) { rows.add(START_GAP_ROW); rows.add(PARK_INTAKE_ROW); }
        if(angled) rows.addAll(Arrays.asList(ANGLED_ROWS));
        rows.addAll(Arrays.asList(PollenHiveSettings.LAUNCHER_GAINS)); // v70: always last
        values=new PollenHiveSettings.Values(rows.toArray(new PollenHiveSettings.Row[0]),secondary); v=values.v;
    }
    /** Match 2 (v39) INIT order, after Alliance/side: the rows a driver checks or might change. Keys a
     * mode doesn't have are skipped. Everything else follows, never-changed rows last. Execution is
     * never shown: every hive mode runs LIVE. */
    private static final String[] PRIMARY_FIRST={START_GAP,"startDelay","launcher","launcherP","launcherF","matchTravelPower","matchFirstFeed",
        "matchSecondFeed","matchGardenPasses",PARK_INTAKE,"parkActiveAt","clearOut",SHOT_LEFT,SHOT_AWAY,AIM_LEFT,"parkIdleAt","matchParkSeconds"};
    private static final String[] SECONDARY_FIRST={"launcher","launcherP","launcherF","matchFlowerShakes","matchFlowerCleanup",
        "collectionEntryLeft","matchTravelPower","matchFirstFeed","matchSecondFeed","parkActiveAt","clearOut","startDelay",
        SHOT_LEFT,SHOT_AWAY,AIM_LEFT,"parkIdleAt","matchParkSeconds"};
    private static final String[] MAKE_ROOM_FIRST={"launcher","launcherP","launcherF","firstFeed","parkMargin","startDelay"};
    private static final String[] SHOT_FIRST={START_GAP,"launcher","launcherP","launcherF","firstFeed","firstWindow","feedAgitator",
        "feedPausePct","startDelay"};
    private static final String[] GARDEN_FIRST={START_GAP,"travelPower","pickupPower","collectHold",
        "clearForward","pickupLeft","pickupForward"};
    /** Rows a Match/Beta mode never uses: listed after the collection tuning, at the very end. */
    private static final String[] MATCH_UNUSED={"firstFeed","secondFeed","firstWindow","travelPower","collectPower",
        "collectHold","feedIntake","clearForward","firstTurnLeft","gardenTurnLeft","pickupLeft","pickupForward",
        "transitHeading","pickupHeading","pickupPower","roomCornerForward","roomCornerLeft","roomParkSecondsLeft"};
    /** Rows the calibration (shot only, garden + return) modes never use, at the very end. */
    private static final String[] PRACTICE_UNUSED={PARK_INTAKE,"launcherP","launcherF","roomCornerForward","roomCornerLeft","roomParkSecondsLeft",
        "collectionEntryForward","collectionEntryLeft","matchTravelPower","matchFirstFeed","matchSecondFeed",
        "matchGardenPasses","matchFlowerShakes","matchFlowerCleanup","matchFeedIntake","matchParkSeconds","clearOut",
        "park","park1Forward","park1Left","park2Forward","park2Left","park3Forward","park3Left","parkMargin"};
    /** Screen order of the route rows, as indexes into values: side (Alliance in a match), then the
     * FIRST rows for this run type, then the rest, unused rows last. Execution is left out. */
    public int[] menuOrder(PollenHiveAuto.Run run) {
        boolean match=run==PollenHiveAuto.Run.MATCH;
        int n=values.rows.length;
        List<Integer> o=new ArrayList<>();
        o.add(values.index("side"));
        String[] first=!match?(run==PollenHiveAuto.Run.SHOT_ONLY?SHOT_FIRST:GARDEN_FIRST)
                :makeRoom?MAKE_ROOM_FIRST:secondary?SECONDARY_FIRST:PRIMARY_FIRST;
        for(String k:first) {
            if(flower&&!secondary&&k.equals("matchGardenPasses")) { addKey(o,"matchFlowerShakes"); addKey(o,"matchFlowerCleanup"); }
            else addKey(o,k);
        }
        List<String> unused=new ArrayList<>(Arrays.asList(match?MATCH_UNUSED:PRACTICE_UNUSED));
        if(match&&makeRoom) unused.clear();
        if(!match) unused.addAll(Arrays.asList("parkActiveAt","parkIdleAt"));
        // The other collection mode's cycle counts do nothing in this mode.
        if(match&&!makeRoom)
            unused.addAll(flower?Arrays.asList("matchGardenPasses"):Arrays.asList("matchFlowerShakes","matchFlowerCleanup"));
        if(match&&!makeRoom) for(int i=0;i<n;i++)
            if(values.rows[i].key.startsWith(COLLECTION_PREFIX)&&!o.contains(i)) o.add(i);
        for(int i=0;i<n;i++) {
            String k=values.rows[i].key;
            if(!o.contains(i)&&!k.equals("execution")&&!unused.contains(k)) o.add(i);
        }
        for(int i=0;i<n;i++) if(!o.contains(i)&&!values.rows[i].key.equals("execution")) o.add(i);
        // Keep the old settings keys readable for saved profiles, but intake power is fixed in auto.
        o.removeIf(i -> Arrays.asList("collectPower", "feedIntake", "matchFeedIntake", "collection.intake")
                .contains(values.rows[i].key));
        if(makeRoom) o.remove(Integer.valueOf(values.index("parkIdleAt")));
        int[] a=new int[o.size()]; for(int i=0;i<a.length;i++) a[i]=o.get(i); return a;
    }
    private void addKey(List<Integer> o,String key) {
        for(int i=0;i<values.rows.length;i++) if(values.rows[i].key.equals(key)&&!o.contains(i)) { o.add(i); return; }
    }
    // Calibration uses the saved side row. Each match starts with a fresh driver choice.
    private static final int USE_PROFILE = -1, DETECT = -2;
    private int matchAlliance = USE_PROFILE;
    public void beginMatchSetup() { matchAlliance = 0; }
    public void selectMatchAlliance(boolean blue) { matchAlliance = blue ? 2 : 1; }
    public boolean needsMatchAlliance() { return matchAlliance == 0; }
    /** v62: START was pressed with no alliance chosen. Sitting still scores nothing, so let the
     * camera pick our cell, as calibration's Side AUTO does. INIT still asks for the choice. */
    public void detectMatchAlliance() { matchAlliance = DETECT; }
    public int side() { return matchAlliance == USE_PROFILE ? (int)v[1] : matchAlliance == DETECT ? 0 : matchAlliance; }
    public static final class Node {
        public final String name;
        public final double x,y,h,power,seconds;
        public final boolean turn,collect;
        /** Short flower swing: brakes later and ramps faster (PollenHiveMotion.SWING_*), so the swing
         * power setting is actually reached on a 1-3 in leg. */
        public final boolean swing;
        Node(String name,double x,double y,double h,double power,boolean turn,boolean collect,double seconds) {
            this(name,x,y,h,power,turn,collect,seconds,false);
        }
        Node(String name,double x,double y,double h,double power,boolean turn,boolean collect,double seconds,boolean swing) {
            this.name=name; this.x=x; this.y=y; this.h=Math.toRadians(h); this.power=power;
            this.turn=turn; this.collect=collect; this.seconds=seconds; this.swing=swing;
        }
    }
    private Node move(String name,double xCm,double yCm,double h,boolean collect) {
        return new Node(name,xCm/2.54,yCm/2.54,h,collect?v[20]:v[7],false,collect,0);
    }
    private Node transit(String name,double xCm,double yCm,double power) {
        return new Node(name,xCm/2.54,yCm/2.54,0,power,false,false,0);
    }
    public Node[] garden() {
        double f=v[13], side=v[16]+hiveLeftCm(), near=v[17]; // pickup left: field-fixed (v43)
        // Keep the starting heading: back clear, strafe to the row, drive front-first
        // into collection, then back out and retrace the corridor to the shooting pose.
        return new Node[]{
            move("CLEAR END WALL",f,0,0,false),
            move("STRAFE TO GARDEN",f,side,0,false),
            move("COLLECT TOWARD WALL",near,side,0,true),
            new Node("COLLECT HOLD",near/2.54,side/2.54,0,0,false,true,Math.max(.02,v[10])),
            move("BACK AWAY FROM WALL",f,side,0,false),
            move("RETURN ACROSS",f,0,0,false),
            move("RETURN SHOOT POSITION",0,0,0,false)};
    }
    /** Where both volleys are shot from, inches from START (x forward, y left), and the heading
     * (radians, +left) that aims there. The start itself (0, 0, 0) except in angled mode. */
    double shotX() { shot(); return shotX; }
    double shotY() { shot(); return shotY; }
    double shotHeading() { shot(); return shotH; }
    private void shot() {
        if(!angled) { shotX=shotY=shotH=0; return; }
        shotX=values.get(SHOT_AWAY); shotY=values.get(SHOT_LEFT);
        // v41: the aim allows for where the cell's middle really is relative to the start.
        shotH=Math.toRadians(PollenFieldGeometry.aimDegrees(shotX,shotY,values.get(AIM_LEFT),
                secondary?PollenFieldGeometry.cellLeftOfStartInches(true):hiveLeftCm()/PollenFieldGeometry.INCH_TO_CM));
    }
    /** Angled mode: the primary drives one straight leg from the start to the shot spot (no turn; the aim turn
     * happens there, clear of the wall). */
    public Node[] toShot() {
        // Secondary (v41): its start is 1 in from the flower, so it backs straight off the wall
        // first (clear of the flower at about 5 in), then slides to the spot.
        if(secondary) return new Node[]{transit("CLEAR END WALL",shotX()*2.54,0,v[MATCH_TRAVEL_POWER]),
                heading(transit("TO SHOT SPOT",shotX()*2.54,shotY()*2.54,v[MATCH_TRAVEL_POWER]),aimOnTheWay())};
        return new Node[]{transit("TO SHOT SPOT",shotX()*2.54,shotY()*2.54,v[MATCH_TRAVEL_POWER])};
    }
    /** v73: the secondary turns to its shot heading while it slides to the spot, not after it. A leg
     * further than 12 degrees off its heading only turns, so a bigger aim still turns at the spot. */
    static final double AIM_ON_THE_WAY_DEG=11;
    private double aimOnTheWay() {
        return secondary&&angled&&Math.abs(Math.toDegrees(shotHeading()))<=AIM_ON_THE_WAY_DEG?shotHeading():0;
    }
    /** Seconds to turn between the shot heading and straight (0 when not angled). */
    double aimTurnSeconds() {
        return angled?PollenOdometryDrive.turnPlannedSeconds(Math.toDegrees(shotHeading()),v[8]):0;
    }
    /** Route heading (radians) with the intake toward what it picks up: the end wall, or for the side
     * flower a quarter turn from there, toward the side wall on the left. */
    public double collectHeading() {
        return pickup==Pickup.SIDE_FLOWER?PollenFacing.COLLECT_HEADING_RAD-Math.PI/2:PollenFacing.COLLECT_HEADING_RAD;
    }
    private String entryName() { return flower?"ALIGN WITH FLOWER":"ALIGN WITH GARDEN"; }
    /** Back clear of the end wall, then line up with the correct collection entry.
     * v58: when the intake faces the hive at the start (PollenFacing.turnsToCollect), the robot also
     * turns around in place, intake toward the end wall, at the first point of this trip where the
     * turning footprint clears the walls, the center seam and the field obstacles (TURN INTAKE TO
     * WALL); the legs after the turn keep the turned heading. */
    public Node[] collectionOutbound() {
        double clear=v[COLLECTION_ENTRY_FORWARD], left=v[COLLECTION_ENTRY_LEFT]+hiveLeftCm();
        double power=v[MATCH_TRAVEL_POWER];
        // Angled: already off the wall at the shot spot; one straight leg to the garden entry.
        Node[] legs=angled?new Node[]{transit(entryName(),clear,left,power)}
                :new Node[]{transit("CLEAR END WALL",clear,0,power),
                transit(entryName(),clear,left,power)};
        if(collectHeading()==0) return legs;
        return withTurn(legs,shotX(),shotY(),shotHeading(),0,collectHeading(),"TURN INTAKE TO WALL",0);
    }
    /** Back clear on the current lane before crossing to the original shooting pose. The robot is
     * at (x, y) inches with its collection heading. */
    public Node[] collectionReturn(double x,double y) { return collectionReturn(x,y,collectHeading()); }
    /** Same, from a robot whose route heading is h (radians). v58: a robot turned around to collect
     * backs clear of the collection site still turned, then turns back (TURN SHOOTER TO HIVE) at the
     * first later point where the turning footprint fits. */
    public Node[] collectionReturn(double x,double y,double h) {
        double clear=Math.max(x*2.54,v[COLLECTION_ENTRY_FORWARD]);
        double power=v[MATCH_TRAVEL_POWER];
        // The side flower is on our left: back straight off the side wall, not off the end wall.
        Node[] legs=pickup==Pickup.SIDE_FLOWER
                ?new Node[]{transit("CLEAR COLLECTION SITE",x*2.54,Math.min(y*2.54,v[COLLECTION_ENTRY_LEFT]+hiveLeftCm()),power),
                transit("RETURN SHOOT POSITION",shotX()*2.54,shotY()*2.54,power)}
                :angled?new Node[]{transit("CLEAR COLLECTION SITE",clear,y*2.54,power),
                transit("RETURN SHOOT POSITION",shotX()*2.54,shotY()*2.54,power)}
                :new Node[]{transit("CLEAR COLLECTION SITE",clear,y*2.54,power),
                transit("RETURN ACROSS",clear,0,power),transit("RETURN SHOOT POSITION",0,0,power)};
        boolean turned=collectHeading()!=0
                &&Math.abs(PollenOdometryDrive.wrap(h-collectHeading()))<Math.abs(collectHeading())/2;
        if(!turned) return legs;
        return withTurn(legs,x,y,h,collectHeading(),aimOnTheWay(),"TURN SHOOTER TO HIVE",1);
    }
    /** v58 turnaround: legs before the turn keep heading fromH, the turn happens in place, the legs
     * after it use toH. The turn goes at the first point along the legs (every inch, from the start of
     * leg firstLeg; the start of leg 0 is (x0, y0)) where a full turn's footprint fits. A leg that is
     * cut there ends at that point and goes on after the turn. Refuse an impossible turn at INIT
     * or stop on a live route fault. Never append an unchecked turn at the end of a leg.
     * A turn at (x0, y0) itself first settles exactly there (TO TURN SPOT, heading h0): a robot that
     * shot from up to 3 in off the spot would otherwise fail the turn's 1 in position check. */
    private Node[] withTurn(Node[] legs,double x0,double y0,double h0,double fromH,double toH,String name,int firstLeg) {
        List<Node> out=new ArrayList<>();
        double px=x0,py=y0;
        boolean turned=false;
        for(int i=0;i<legs.length;i++) {
            Node n=legs[i];
            if(!turned&&i>=firstLeg) {
                double length=Math.hypot(n.x-px,n.y-py);
                int steps=Math.max(1,(int)Math.ceil(length));
                for(int j=0;j<=steps&&!turned;j++) {
                    double t=(double)j/steps, tx=px+(n.x-px)*t, ty=py+(n.y-py)*t;
                    if(!turnFits(tx,ty)) continue;
                    if(j>0) out.add(new Node(n.name,tx,ty,Math.toDegrees(fromH),n.power,false,n.collect,0,n.swing));
                    else if(i==0) out.add(new Node("TO TURN SPOT",tx,ty,Math.toDegrees(h0),n.power,false,false,0));
                    out.add(new Node(name,tx,ty,Math.toDegrees(toH),turnAroundPower(),true,false,0));
                    turned=true;
                    if(j==steps) { px=n.x; py=n.y; n=null; }
                }
            }
            if(n!=null) out.add(heading(n,turned?toH:fromH));
            if(n!=null||!turned) { px=legs[i].x; py=legs[i].y; }
        }
        if(!turned) throw new IllegalArgumentException(name+": no room to turn with drift allowance");
        return out.toArray(new Node[0]);
    }
    /** v58: the collection turnarounds cost about two 180 degree turns per trip, so they turn at least
     * this hard (the Turn power row, if higher). A GUESS: watch the first turnarounds. */
    static final double TURN_AROUND_MIN_POWER=.6;
    double turnAroundPower() { return Math.max(v[8],TURN_AROUND_MIN_POWER); }
    /** Legs that all face the hive, for a robot now facing h (radians): turn at the first point along
     * them with room (TURN TO PARK). With no room anywhere, keep facing h and drive them anyway:
     * a crooked park beats none. */
    Node[] turnFirst(Node[] legs,double x,double y,double h) {
        if(legs.length==0) return legs;
        try { return withTurn(legs,x,y,h,h,0,"TURN TO PARK",0); }
        catch(IllegalArgumentException noRoom) { return atHeading(legs,h); }
    }
    static Node[] atHeading(Node[] legs,double h) {
        List<Node> out=new ArrayList<>();
        for(Node n:legs) if(!n.turn) out.add(heading(n,h));
        return out.toArray(new Node[0]);
    }
    static Node[] limitPower(Node[] legs,double power) {
        Node[] out=new Node[legs.length];
        for(int i=0;i<legs.length;i++) { Node n=legs[i];
            out[i]=new Node(n.name,n.x,n.y,Math.toDegrees(n.h),Math.min(n.power,power),n.turn,n.collect,n.seconds,n.swing); }
        return out;
    }
    private static Node heading(Node n,double h) {
        return new Node(n.name,n.x,n.y,Math.toDegrees(h),n.power,n.turn,n.collect,n.seconds,n.swing);
    }
    /** A full turn in place at (x, y) inches from START keeps the footprint off every wall, the seam
     * and the field obstacles (the same checker as the routes). */
    boolean turnFits(double x,double y) {
        // The corners of an 18 in square sweep a circle. Allow the entire permitted drift too.
        double radius=PollenFieldGeometry.ROBOT_HALF_INCHES*Math.sqrt(2)+PollenHiveMotion.TURN_DRIFT_IN;
        try { checkRouteExtent(x,y,radius,"TURN AROUND"); return true; }
        catch(IllegalArgumentException ex) { return false; }
    }
    /** Budget to reach the first pickup and get back to the park route. Even a partial
     * collection helps TeleOp. No charge for a complete drain, aim or second volley.
     * Allow time to reach the first flower shake or garden pass. These are simulation
     * estimates to check against the first field traces with the new robot. */
    double pickupTripSeconds() {
        Node[] out=collectionOutbound();
        Node entry=out[out.length-1];
        double travel=Math.max(clearOutSeconds(),planned(out,shotX(),shotY()));
        double back=parkApproachSeconds(collectionReturn(entry.x,entry.y),entry.x,entry.y,collectHeading());
        double firstPickup=flower?3.5:2.5;
        if(pickup==Pickup.ANGLED_GARDEN) firstPickup+=gardenTurnSeconds();
        return travel+firstPickup+back;
    }
    // Desktop timing for leaving the side wall. Larger angles first move off it square.
    private double gardenTurnSeconds() {
        return values.get("collection.angleDeg")>11.5?1.5:.75;
    }
    double collectionEstimate() {
        // Approximate process time from field traces with the requested cycle counts. Flower: v72 traces,
        // less the 1.4 s saved in v73 (shorter push at the flower, intake finishes on the way back).
        double process=flower?6.9+(v[MATCH_FLOWER_SHAKES]-2)*1.4+(v[MATCH_FLOWER_CLEANUP]-1)*1.05
                :5.5+(v[MATCH_GARDEN_PASSES]-1)*2;
        // A recovery pass is optional and checks the live park reserve before it starts.
        if(pickup==Pickup.ANGLED_GARDEN) process+=gardenTurnSeconds()+.75; // straighten
        PollenHiveSettings.Values tuning=collectionSettings();
        double exitX=secondary?(v[COLLECTION_ENTRY_FORWARD]-tuning.get("gap")+tuning.get("back"))/2.54:0;
        double exitY=secondary?v[COLLECTION_ENTRY_LEFT]/2.54:
                PollenFieldGeometry.END_WALL_INCHES-PollenFieldGeometry.ROBOT_HALF_INCHES+startXInches();
        if(pickup==Pickup.SIDE_FLOWER) {
            exitX=v[COLLECTION_ENTRY_FORWARD]/2.54;
            exitY=(v[COLLECTION_ENTRY_LEFT]+hiveLeftCm()+tuning.get("gap")-tuning.get("back"))/2.54;
        }
        return planned(collectionOutbound(),shotX(),shotY())+process+planned(collectionReturn(exitX,exitY),exitX,exitY)
                +2*aimTurnSeconds()+.5;
    }
    PollenCollectionSequence.Kind collectionKind() {
        if(pickup==Pickup.SIDE_FLOWER) return PollenCollectionSequence.Kind.SIDE_FLOWER;
        return flower?PollenCollectionSequence.Kind.FLOWER
                :pickup==Pickup.ANGLED_GARDEN?PollenCollectionSequence.Kind.ANGLED_GARDEN:PollenCollectionSequence.Kind.GARDEN;
    }
    PollenHiveSettings.Values collectionSettings() {
        PollenHiveSettings.Values settings=PollenCollectionSequence.settings(collectionKind());
        for(int i=PollenHiveSettings.ROUTE.length;i<v.length;i++) {
            if(!values.rows[i].key.startsWith(COLLECTION_PREFIX)) continue;
            String key=values.rows[i].key.substring(COLLECTION_PREFIX.length());
            settings.v[settings.index(key)]=v[i];
        }
        if(flower) {
            settings.v[settings.index("shakes")]=v[MATCH_FLOWER_SHAKES];
            settings.v[settings.index("repeats")]=v[MATCH_FLOWER_CLEANUP];
        } else {
            settings.v[settings.index("repeats")]=v[MATCH_GARDEN_PASSES]-1;
        }
        return settings;
    }
    /** Seconds the agitator and launcher keep running together after a match volley ends, to empty the robot. */
    double clearOutSeconds() { return v[CLEAR_OUT]; }
    /** Paced feed: pause the agitator below this fraction of the launcher target; 0 = never pause. */
    double feedPauseFraction() { return v[FEED_PAUSE_PCT]/100; }
    /** Fast mode: one short leg back onto the shot spot when the return stopped just off it. */
    Node returnNudge() { return transit("RETURN NUDGE",shotX()*2.54,shotY()*2.54,v[MATCH_TRAVEL_POWER]); }
    double feedDuration(boolean second, boolean collectionMatch) {
        if(collectionMatch) return v[second?MATCH_SECOND_FEED:MATCH_FIRST_FEED];
        return v[second?4:3];
    }
    void validateCollection() {
        double forward=v[COLLECTION_ENTRY_FORWARD], left=v[COLLECTION_ENTRY_LEFT];
        if(forward<20.32||forward>(pickup==Pickup.SIDE_FLOWER?115:75)||(secondary?(left>=0||left< -150):(left<=0||left>150)))
            throw new IllegalArgumentException("Invalid match collection entry");
        if(v[MATCH_TRAVEL_POWER]<.1||v[MATCH_TRAVEL_POWER]>1)
            throw new IllegalArgumentException("Invalid match travel power");
        for(int i:new int[]{MATCH_FIRST_FEED,MATCH_SECOND_FEED})
            if(v[i]<0||v[i]>20) throw new IllegalArgumentException("Invalid beta feed duration");
        if(v[CLEAR_OUT]<0||v[CLEAR_OUT]>6) throw new IllegalArgumentException("Invalid clear-out time");
        if(v[MATCH_PARK_SECONDS]<.5||v[MATCH_PARK_SECONDS]>20) throw new IllegalArgumentException("Invalid beta measured parking time");
        PollenCollectionSequence.validate(collectionKind(),collectionSettings());
        if(angled) {
            checkPark(toShot(),0,0);
            // The aim turn happens at the spot: the turned footprint must clear the wall.
            for(int d=0;d<=Math.ceil(Math.abs(Math.toDegrees(shotHeading())));d++)
                checkFootprint(shotX(),shotY(),Math.copySign(Math.min(Math.toRadians(d),Math.abs(shotHeading())),shotHeading()),"AIM TURN");
            checkPark(collectionPark(),shotX(),shotY());
        }
        checkPark(collectionOutbound(),shotX(),shotY());
        collectionEstimate(); // validate the nominal return turn too
    }
    public Node[] park() { return park(v[7]); }
    boolean parkEnabled() { return v[21]!=0; }
    /** Time from shot spot to settled park, including heading recovery during travel. */
    double collectionParkSeconds() {
        return Math.max(v[MATCH_PARK_SECONDS], planned(collectionPark(), shotX(), shotY())+aimTurnSeconds());
    }
    double parkMargin() { return makeRoom?v[PARK_MARGIN]:30-v[PARK_MARGIN]; }
    double activeParkAt() { return 30-parkMargin(); }
    double idleParkAt() { return Math.min(activeParkAt(),values.get("parkIdleAt")); }
    /** Flower modes with "Beta flower forward-back cycles" = 0: no flower trip at all. After its first
     * volley the robot stays at its shooting position until the park deadline, then parks. */
    boolean flowerDrainOff() { return flower&&values.get("matchFlowerCleanup")==0; }
    double cornerParkReserve(double x,double y) {
        Node[] park=cornerPark();
        return planned(park,x,y)+park.length*PARK_SETTLE_PER_LEG+parkMargin();
    }
    double cornerDepartureReserve() {
        Node[] approach=corner();
        Node end=approach[approach.length-1];
        // The base estimate understates braking and settling at the corner waypoints in simulation.
        return planned(approach)+approach.length*PARK_SETTLE_PER_LEG+cornerParkReserve(end.x,end.y);
    }
    /** Angled: parks from the shot spot, already off the wall, so it skips PARK CLEAR. */
    public Node[] collectionPark() {
        Node[] park=park(v[MATCH_TRAVEL_POWER]);
        // Secondary angled: straight from the spot to the slot (its PARK CORNER is back in the start lane).
        if(angled&&secondary&&park.length>1) return Arrays.copyOfRange(park,park.length-1,park.length);
        return angled&&park.length>1?Arrays.copyOfRange(park,1,park.length):park;
    }
    private Node[] park(double power) {
        if(v[21]==0) return new Node[0];
        double shift=hiveLeftCm(); // field-fixed corner and slot; PARK CLEAR only backs off the wall
        return new Node[]{transit("PARK CLEAR",v[22],v[23],power),
            transit("PARK CORNER",v[24],v[25]+shift,power),transit("PARK",v[26],v[27]+shift,power)};
    }
    /** Make room: clear the flower (Park1 forward), slide right along the end wall to the side
     * wall, then back into the corner. */
    public Node[] corner() {
        return new Node[]{move("ROOM CLEAR FLOWER",v[22],0,0,false),
            move("ROOM TO SIDE WALL",v[22],v[ROOM_LEFT],0,false),
            move("ROOM CORNER",v[ROOM_FORWARD],v[ROOM_LEFT],0,false)};
    }
    /** Make room: from the corner straight to the same final parking spot as park(). */
    public Node[] cornerPark() {
        if(v[21]==0) return new Node[0];
        return new Node[]{move("PARK",v[26],v[27],0,false)};
    }
    public static double planned(Node[] nodes) {
        return planned(nodes,0,0);
    }
    /** Estimated seconds for nodes that start at (x, y) inches from START. */
    public static double planned(Node[] nodes,double startX,double startY) {
        return planned(nodes,startX,startY,0);
    }
    /** Include time to settle each remaining leg, including a turn already in progress. */
    static double parkApproachSeconds(Node[] legs,double x,double y,double h) {
        return planned(legs,x,y,h)+legs.length*PARK_SETTLE_PER_LEG;
    }
    private static double planned(Node[] nodes,double startX,double startY,double h) {
        double x=startX,y=startY,total=0;
        for(Node n:nodes) {
            if(n.seconds>0) total+=n.seconds;
            else if(n.turn) total+=PollenOdometryDrive.turnPlannedSeconds(Math.toDegrees(PollenOdometryDrive.wrap(n.h-h)),n.power);
            else total+=PollenOdometryDrive.plannedSeconds(Math.hypot(n.x-x,n.y-y)*2.54,n.power);
            x=n.x; y=n.y; h=n.h;
        }
        return total+nodes.length*.04;
    }
    public void validateForStart() {
        validateForStart(false);
    }
    void validateForStart(boolean collectionMatch) {
        if (needsMatchAlliance()) throw new IllegalArgumentException("Choose alliance: D-pad LEFT red / RIGHT blue");
        validate(collectionMatch);
    }

    public void validate() { validate(false); }

    void validate(boolean collectionMatch) {
        for(double d:v) if(!Double.isFinite(d)) throw new IllegalArgumentException("Nonfinite setting");
        if(parkMargin()<0||parkMargin()>PollenConfig.MAX_PARK_MARGIN) throw new IllegalArgumentException("Invalid park margin");
        if(collectionMatch&&!makeRoom&&(values.get("parkIdleAt")<20||values.get("parkIdleAt")>30))
            throw new IllegalArgumentException("Invalid idle park time");
        if(v[0]<0||v[0]>2||v[1]<0||v[1]>2||v[6]<500||v[6]>2500)
            throw new IllegalArgumentException("Invalid execution/side/velocity");
        for(int i:new int[]{7,8,20}) if(v[i]<.1||v[i]>.8) throw new IllegalArgumentException("Invalid drive power");
        for(int i:new int[]{9,11,12}) if(v[i]<0||v[i]>1) throw new IllegalArgumentException("Invalid mechanism power");
        for(int i:new int[]{2,3,4,5,10}) if(v[i]<0||v[i]>20) throw new IllegalArgumentException("Invalid duration");
        if(v[21]!=0&&v[21]!=1) throw new IllegalArgumentException("Invalid park choice");
        if(!secondary) checkGarden();
        if(makeRoom) {
            Node c=corner()[2];
            checkPark(corner(),0,0);
            checkPark(cornerPark(),c.x,c.y);
            if(cornerDepartureReserve()+v[2]>=27) throw new IllegalArgumentException("Departure exceeds time budget");
        } else {
            checkPark(park(),0,0);
            if(collectionMatch) validateCollection();
            else if(planned(park())+v[2]+parkMargin()>=27) throw new IllegalArgumentException("Departure exceeds time budget");
        }
    }
    private void checkGarden() {
        // Check nominal rigid footprint continuously along each translation and one-degree turn.
        // Deliberately strict: edits that hit a wall, frame, flower, or cross alliance midline fail INIT.
        double x=0,y=0,h=0;
        for(Node n:garden()) {
            double dh=PollenOdometryDrive.wrap(n.h-h);
            if(!n.turn && Math.abs(dh)>Math.toRadians(.01)) throw new IllegalArgumentException("Translation heading mismatch");
            int steps=n.turn?Math.max(1,(int)Math.ceil(Math.abs(Math.toDegrees(dh)))):
                    Math.max(1,(int)Math.ceil(Math.hypot(n.x-x,n.y-y)/.1));
            if(n.turn && Math.hypot(n.x-x,n.y-y)>.01) throw new IllegalArgumentException("Turn must stay in place");
            for(int j=0;j<=steps;j++) {
                double t=(double)j/steps;
                checkFootprint(x+(n.x-x)*t,y+(n.y-y)*t,h+dh*t,n.name);
            }
            x=n.x; y=n.y; h=n.h;
        }
    }
    /** v82: driving these legs from (x, y) inches keeps the footprint off the walls and obstacles. */
    boolean pathClear(Node[] legs,double x,double y) {
        try { checkPark(legs,x,y); return true; } catch(IllegalArgumentException blocked) { return false; }
    }
    private void checkPark(Node[] nodes,double x,double y) {
        for(Node n:nodes) {
            int steps=Math.max(1,(int)Math.ceil(Math.hypot(n.x-x,n.y-y)/.1));
            for(int j=0;j<=steps;j++) {
                double t=(double)j/steps, f=x+(n.x-x)*t, l=y+(n.y-y)*t;
                checkFootprint(f,l,0,n.name);
            }
            x=n.x; y=n.y;
        }
    }
    private void checkFootprint(double f,double l,double h,String label) {
        checkRouteExtent(f,l,9*(Math.abs(Math.cos(h))+Math.abs(Math.sin(h))),label);
    }
    private void checkRouteExtent(double f,double l,double extent,String label) {
        double x=secondary?PollenFieldGeometry.SUPPORT_START_X_INCHES+l:startXInches()-l;
        double z=secondary?PollenFieldGeometry.supportStartZInches()+f:PollenFieldGeometry.END_WALL_INCHES-9-f;
        checkExtent(x,z,extent,label);
    }
    private static void checkExtent(double x,double z,double extent,String label) {
        if(x-extent< -70.585-1e-7 || x+extent>1e-7 || z+extent>70.585+1e-7 || z-extent< -70.585)
            throw new IllegalArgumentException(label+": footprint crosses wall/midline");
        // Conservative axis-aligned bounding box of the rotated robot against saved CAD envelopes.
        double[][] obstacles={{-24.729,24.742,-25.071,25.071},{-71.794,-65.630,20.058,26.727},
            {-26.727,-20.058,-71.794,-65.630}};
        for(double[] b:obstacles) if(x+extent>b[0]&&x-extent<b[1]&&z+extent>b[2]&&z-extent<b[3])
            throw new IllegalArgumentException(label+": footprint intersects field obstacle");
    }
    /** Every setting with its key, for the robot log. */
    @Override public String toString() {
        StringBuilder b=new StringBuilder();
        for(int i=0;i<v.length;i++) b.append(i==0?"":", ").append(values.rows[i].key).append('=').append(i==1 ? side() : v[i]);
        return b.toString();
    }
}
