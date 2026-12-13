package org.firstinspires.ftc.teamcode.pollen;

import java.util.Arrays;
import java.util.Locale;

/** Pure autonomous controller shared by dry-run, drive-only and live robot execution. */
public final class PollenHiveAuto {
    private static final double HIVE_UP_BEFORE_VOLLEY_S = 1.0;
    private static final double RETURN_ALIGNMENT_DEG = .75;
    /** Beta/match return volley: how far from the shot spot still counts as there (inches).
     * 2026-11-21 v48-v50 primary angled returns stopped 0.40-0.65 in off, and the two past 0.5 in
     * skipped a loaded volley; 1 in keeps those shots. The first shot keeps 0.5 in. */
    static final double RETURN_SHOT_TOLERANCE_IN = 1.0;
    /** Beta/match modes always shoot once they reach the spot (v53): too many balls on board risks
     * a penalty. Within this distance the robot still turns to the aim first; further off it shoots
     * from where it stopped. Camera rules are unchanged: the primary's first volley never checks
     * (its cell starts UP); its return volley and the secondary preload need the cell UP. */
    static final double MUST_SHOOT_ALIGN_IN = 3.0;
    private static final double MAX_LOOP_GAP_S = 0.25;
    /** v62: a match volley that waits for launcher speed also starts once the launcher has been on for
     * the normal spin-up time and holds this fraction of its target. On 2026-12-11 (11.7 V) the
     * weighted wheel levelled off at 95 %, just under the 96 % "ready" speed, so the wait could have
     * lasted until park. A dead or jammed launcher still never feeds. */
    static final double STEADY_LAUNCHER_FRACTION = .90;
    /** v62, match autos: a blocked park leg waits this long, then tries again at no more than this power.
     * A robot facing further than this from the hive turns back before its park legs. */
    /** v81: on 2026-12-12 a ball stopped the turn away from the flower 6-8 degrees short, and the robot
     * pushed at it until 30 s. On the way home or to park, a turn stuck this long is left unfinished:
     * the robot drives off at the heading it has and straightens later. Further from done than
     * LEAVE_TURN_MAX_DEG (only the garden's 180), it uses the normal retries instead. Still facing the
     * flower (90) is fine: that is the drive out, backwards. */
    static final double LEAVE_TURN_S = .6, LEAVE_TURN_MAX_DEG = 100, RETRY_TURN_S = 1;
    static final double TURN_BEFORE_PARK_DEG = 30, PARK_RETRY_WAIT_S = .5, PARK_RETRY_POWER = .6;
    public enum Run { MATCH, SHOT_ONLY, GARDEN_RETURN }
    /** ROOM = make room: driving to the corner; WAIT = parked in the corner until park time. */
    public enum Phase { DELAY, TO_SHOT, FIRST, OUTBOUND, GARDEN, FLOWER, RETURN, SETTLE, ALIGN_SHOT, SECOND, ROOM, WAIT, PARK_WAIT, PARK, DONE }
    public static final class Output {
        public double forward,strafe,turn,launcher,intake,agitator;
        public boolean finished,feed,drainerDown,drainerShoot; // drainerShoot (v63): partly down, out of the shot's way
        public String phase,reason,decision;
    }
    private final PollenHiveRoute config;
    private final Run run;
    private final IsHiveReadyForShot hive;
    private final PollenCollectionSequence.Kind collectionKind;
    private final double collectionEstimate, collectionParkReserve, pickupTripSeconds;
    private final int cutoffSeconds;
    /** Shooting pose: the start, or the angled mode's spot and aim heading (inches, radians). */
    private final double shotX,shotY,shotH;
    /** The first volley is over (or skipped); before that, angled SETTLE leads to FIRST. */
    private boolean firstShotDone;
    // An encoder reading and feed command cannot count balls, but zero of either is a warning.
    private boolean preloadFeedSeen;
    private Phase phase=Phase.DELAY;
    private PollenHiveMotion motion;
    private PollenCollectionSequence collection;
    private double began,phaseAt,previous=Double.NaN,feedSeconds,settledAt=Double.NaN,px,py,ph;
    private double hiveUpSince=Double.NaN;
    /** v73: the intake finishes pulling in balls until then, while the robot already turns back. */
    private double intakeUntil=Double.NEGATIVE_INFINITY;
    /** v73: the gentle agitator during collection waits until the flywheel is slower than this. */
    private static final double FLYWHEEL_SLOW_TPS=300;
    private double alignUntil;
    /** Clear-out after a volley: agitator and launcher keep running until this time. */
    private double clearOutUntil=Double.NEGATIVE_INFINITY;
    private boolean started,wasFeeding,departed,hiveUpLatched;
    /** Paced feed: agitator held while the launcher recovers. Fast mode: return nudge used. */
    private boolean feedPaused,nudged;
    /** Primary: the aim turn gave up for this approach, so shoot from the current heading. */
    private boolean aimGivenUp;
    /** Where the current volley started: the motion check measures from here (v53). */
    private double volleyX,volleyY,volleyH;
    private String reason="",motionPhase="",decision="before first tick";
    // v62: a match auto never quits while it can still drive. See motionFailed().
    private int legRetries,parkRetries;
    private double parkRetryAt=Double.NEGATIVE_INFINITY;
    private boolean reaimed,havePose,leftTurn,spotBlocked,weakDrive;
    private double launcherOnAt=Double.NaN,launcherLastOn=Double.NEGATIVE_INFINITY;
    public PollenHiveAuto(PollenHiveRoute config,IsHiveReadyForShot hive) { this(config,hive,Run.MATCH); }
    public PollenHiveAuto(PollenHiveRoute config,IsHiveReadyForShot hive,Run run) {
        this.config=config; this.hive=hive; this.run=run;
        collectionKind=run==Run.MATCH&&!config.makeRoom?config.collectionKind():null;
        config.validateForStart(collectionKind!=null);
        pickupTripSeconds=collectionKind==null?0:config.pickupTripSeconds();
        collectionEstimate=collectionKind==null?0:config.collectionEstimate();
        collectionParkReserve=collectionKind==null?0:config.collectionParkSeconds()+config.parkMargin();
        cutoffSeconds=collectionKind==null?27:30;
        shotX=config.shotX(); shotY=config.shotY(); shotH=config.shotHeading();
    }
    /** Angled mode drives to its shot spot before the first volley (match runs only). */
    private boolean angledStart() { return config.angled&&collectionKind!=null; }
    /** Beta/match modes never skip a volley for being off the spot (v53): too many balls on board
     * risks a penalty. The secondary still waits for its cell to tip UP before the first volley. */
    private boolean mustShoot() { return collectionKind!=null; }
    public void start(double now) { start(now,now); }
    void start(double now,double timerStart) { began=timerStart; phaseAt=previous=now; started=true; hive.reset(); }
    /** Which volleys wait for the camera to latch our cell UP. The secondary's preload never needs
     * the partner again: its cell needs about 8 balls to tip, so after our 4 preload pollen it is
     * still UP when we come back from the flower. Its return volley (Secondary Shooter + Flower)
     * feeds as soon as it is settled with the launcher at speed (v40, match 2). The primary's
     * return volley still waits for UP: its preload tips its own cell DOWN. */
    boolean checksHive() {
        if(phase==Phase.SECOND) return !(config.secondary&&collectionKind!=null);
        return phase==Phase.FIRST&&config.secondary;
    }
    public Output stop(String why) { phase=Phase.DONE; reason=why; wasFeeding=false; endClearOut(); return zero(); }
    private Output zero() { Output o=new Output(); o.phase=phase.toString(); o.reason=reason; o.decision=decision; o.finished=phase==Phase.DONE; return o; }
    public Output tick(double now,IsHiveReadyForShot.Frame frame,double x,double y,double h,double velocity,boolean odometryReady) {
        if(!started) return stop("Not started");
        if(phase==Phase.DONE) return zero();
        boolean match=collectionKind!=null;
        double dt=now-previous; previous=now;
        decision=String.format(Locale.US,"evaluated=%s dt=%.4f odometry_ready=%s launcher_tps=%.2f",phase,dt,odometryReady,velocity);
        if(!Double.isFinite(now)||dt<0||(!match&&dt>MAX_LOOP_GAP_S)) return stop("Control loop stalled/invalid clock");
        if(dt>MAX_LOOP_GAP_S) { skipTime(dt); decision+=" loop_gap_resumed=true"; }
        if(now-began>=cutoffSeconds) return stop(collectionKind==null?"27 second cutoff":"30 second cutoff during "+phase
                +(motionPhase.isEmpty()?"":": "+motionPhase));
        boolean poseGood=odometryReady&&Double.isFinite(x)&&Double.isFinite(y)&&Double.isFinite(h);
        if(!match&&(!poseGood||!Double.isFinite(velocity))) return stop("Invalid odometry/launcher reading");
        if(!Double.isFinite(velocity)) velocity=0;
        if(!poseGood) {
            if(wasFeeding&&havePose) { x=px; y=py; h=ph; } // a standing volley does not need odometry
            else {
                // Never drive blind: stand still, and carry on where we were when the position returns.
                skipTime(dt); phaseAt+=dt; alignUntil+=dt;
                Output hold=zero(); hold.reason="No position from the Pinpoint; standing still until it returns";
                return hold;
            }
        }
        havePose=true;
        boolean volleyStarted=wasFeeding;
        if(volleyStarted) feedSeconds+=dt;
        wasFeeding=false;
        double distanceFromShot=Math.hypot(x-shotX,y-shotY);
        double headingError=Math.toDegrees(PollenOdometryDrive.wrap(h-shotH));
        boolean atShotPosition=distanceFromShot<=(collectionKind!=null&&firstShotDone
                ?RETURN_SHOT_TOLERANCE_IN:PollenOdometryDrive.POSITION_TOLERANCE_IN);
        boolean headingNeedsCorrection=Math.abs(headingError)>PollenOdometryDrive.HEADING_TOLERANCE_DEG;
        boolean atPose=atShotPosition&&!headingNeedsCorrection;
        double speed=dt>0?Math.hypot(x-px,y-py)/dt:Double.POSITIVE_INFINITY;
        double turnRate=dt>0?PollenOdometryDrive.wrap(h-ph)/dt:Double.POSITIVE_INFINITY;
        double omega=Math.abs(turnRate);
        px=x; py=y; ph=h;
        // Keep the shooting motion check ahead of any deadline-driven departure.
        // Angled: before it leaves for its spot, the robot should still be at the start.
        boolean atStartCheck=!departed&&angledStart();
        // During a volley, measure from where it started: a primary may shoot from off the spot.
        double fromCheck=atStartCheck?Math.hypot(x,y):volleyStarted?Math.hypot(x-volleyX,y-volleyY):distanceFromShot;
        double headingCheck=atStartCheck?Math.toDegrees(PollenOdometryDrive.wrap(h))
                :volleyStarted?Math.toDegrees(PollenOdometryDrive.wrap(h-volleyH)):headingError;
        if((!departed||volleyStarted) && (fromCheck>2 || Math.abs(headingCheck)>10)) {
            if(!match) return stop("Unexpected motion at shooting start (>2 in or >10 deg); inspect drive/mapping/odometry");
            // Bumped. Aim again once per volley where there is an aim turn, otherwise shoot from here.
            departed=true;
            if(volleyStarted) {
                if(!reaimed&&(angledStart()||phase==Phase.SECOND)) {
                    reaimed=true; volleyStarted=false;
                    alignForReturnShot(now,headingError);
                    reason="Bumped during the volley; aiming again";
                } else { volleyX=x; volleyY=y; volleyH=h; }
            }
        }
        double remaining=cutoffSeconds-(now-began);
        double parkReserve=departureReserve();
        // Waiting for a tip with no UP evidence is idle. Once UP is being confirmed,
        // allow the normal latch to complete. Never cut a live feed or clear-out for idle time.
        boolean readySpeed=velocity>=config.v[6]*PollenConfig.LAUNCHER_READY_FRACTION;
        boolean steadySpeed=mustShoot()&&velocity>=config.v[6]*STEADY_LAUNCHER_FRACTION
                &&now-launcherOnAt>=PollenConfig.LAUNCHER_SPINUP_SECONDS;
        boolean waitingForSpeed=(phase==Phase.FIRST||phase==Phase.SECOND)&&!readySpeed&&!steadySpeed
                &&now-phaseAt>=PollenConfig.LAUNCHER_SPINUP_SECONDS;
        boolean idle=collectionKind!=null&&!volleyStarted&&now>=clearOutUntil
                &&(phase==Phase.PARK_WAIT||waitingForSpeed||(checksHive()&&!hive.isHiveReadyForShot(now)));
        if(collectionKind!=null&&config.parkEnabled()&&phase!=Phase.PARK) {
            // A robot that shot from near the spot parks from where it is (v53), not via the spot.
            double nearSpot=mustShoot()&&(phase==Phase.SETTLE||phase==Phase.ALIGN_SHOT||phase==Phase.SECOND
                    ||phase==Phase.PARK_WAIT)?MUST_SHOOT_ALIGN_IN:1.5;
            PollenHiveRoute.Node[] approach=parkApproach(nearSpot,x,y,h);
            parkReserve=collectionParkReserve;
            if(idle) parkReserve+=config.activeParkAt()-config.idleParkAt();
            if(approach!=null) parkReserve+=PollenHiveRoute.parkApproachSeconds(approach,x,y,h);
            // v82: a drive that stops short of points needs longer for every leg. Leave earlier.
            if(weakDrive) parkReserve+=WEAK_DRIVE_S_PER_LEG*((approach==null?0:approach.length)+config.collectionPark().length);
            else if(!firstShotDone) { // v82: never reached the spot: the park drive starts from here instead
                PollenHiveRoute.Node[] direct=config.collectionPark();
                parkReserve+=Math.max(0,PollenHiveRoute.planned(direct,x,y)-PollenHiveRoute.planned(direct,shotX,shotY));
            }
            if(remaining<=parkReserve) {
                startBetaPark(now,String.format(Locale.US,"Park deadline during %s, %.2f s left, %s by %.1f",
                        phase,remaining,idle?"idle":"working",idle?config.idleParkAt():config.activeParkAt()),approach,x,y,h);
                volleyStarted=false;
            }
        }
        // Beta at the spot: stopped is enough; it shoots from wherever the approach ended.
        // Fast mode first tries its one nudge back onto the spot.
        boolean poseOk=atPose||(mustShoot()&&departed&&(!config.fast||nudged)
                &&(phase==Phase.SETTLE||phase==Phase.FIRST||phase==Phase.SECOND));
        if(poseOk&&speed<=1.5&&omega<=Math.toRadians(10)) { if(Double.isNaN(settledAt)) settledAt=now; }
        else settledAt=Double.NaN;
        boolean settled=Double.isFinite(settledAt)&&now-settledAt>=.3;
        boolean checksHive=checksHive();
        // As on the v73 robot, only count UP once settled for the gated volley.
        if(checksHive&&settled) hive.updateForAutonomous(frame,now); else hive.reset();
        boolean hiveReady=checksHive&&hive.isHiveReadyForShot(now);
        if(checksHive) {
            if(!hiveReady) {
                hiveUpSince=Double.NaN;
                if(!volleyStarted) hiveUpLatched=false;
            }
            else if(Double.isNaN(hiveUpSince)) hiveUpSince=now;
            if(now-hiveUpSince>HIVE_UP_BEFORE_VOLLEY_S) hiveUpLatched=true;
        }
        double requested=config.feedDuration(phase==Phase.SECOND,collectionKind!=null);
        double collectionNeed=collectionKind!=null?collectionEstimate:
                run==Run.GARDEN_RETURN?PollenHiveRoute.planned(config.garden())+2:0;
        // This describes the decision INPUTS, before any transition resets phase/feed timers.
        decision=String.format(Locale.US,
                "evaluated=%s dt=%.4f phase_s=%.3f remaining_s=%.3f feed_s=%.3f requested_s=%.3f park_reserve_s=%.3f collection_need_s=%.3f at_pose=%s settled=%s speed_in_s=%.2f omega_deg_s=%.2f speed_ready=%s hive_checked=%s hive_ready=%s hive_up_s=%.3f hive_up_latched=%s",
                phase,dt,now-phaseAt,remaining,feedSeconds,requested,parkReserve,collectionNeed,
                atPose,settled,speed,Math.toDegrees(omega),readySpeed,checksHive,hiveReady,
                hiveReady&&!Double.isNaN(hiveUpSince)?now-hiveUpSince:0,hiveUpLatched);
        if(collectionKind!=null) decision+=idle?" park_plan=idle":" park_plan=working";
        Output o=zero();
        switch(phase) {
            case DELAY:
                if(now-phaseAt>=config.v[2]) {
                    if(run==Run.GARDEN_RETURN) garden(now,"Garden practice");
                    else if(angledStart()) {
                        reason=String.format(Locale.US,"Driving to the angled shot spot (%.1f in away, %.1f in left, aim %.1f deg)",
                                shotX,shotY,Math.toDegrees(shotH));
                        motion=new PollenHiveMotion(config.toShot());
                        enter(Phase.TO_SHOT,now);
                    }
                    else enter(Phase.FIRST,now);
                }
                break;
            case FIRST: case SECOND:
                boolean returnVolley=phase==Phase.SECOND&&collectionKind!=null;
                if((returnVolley||angledStart())&&!volleyStarted&&!aimGivenUp&&atShotPosition&&headingNeedsCorrection) {
                    alignForReturnShot(now,headingError);
                    break;
                }
                if(collectionKind==null&&remaining<=parkReserve) { park(now,"Time reserved for departure"); break; }
                if(config.v[0]==1) { // Route-only bypasses shots, never vision-gates movement.
                    if(run==Run.SHOT_ONLY) return stop("Shot test needs DRY or LIVE execution");
                    if(phase==Phase.FIRST&&collectionKind!=null) outbound(now,"Drive-only skips shot");
                    else if(returnVolley) waitForBetaPark(now,"Returned in DRIVE");
                    else park(now,"Drive-only departure");
                    break;
                }
                boolean firstWindow=collectionKind==null&&!volleyStarted&&phase==Phase.FIRST&&!config.secondary&&now-phaseAt>=config.v[5];
                if(feedSeconds>=requested||firstWindow) {
                    if(run==Run.SHOT_ONLY) return stop(firstWindow?"Shot window ended":"Stationary shot complete");
                    // A finished volley may leave balls behind: keep clearing while the robot moves on.
                    if(collectionKind!=null&&feedSeconds>0) startClearOut(now);
                    if(phase==Phase.FIRST&&collectionKind!=null&&feedSeconds>0) {
                        if(config.flowerDrainOff()) waitForBetaPark(now,"First feed duration complete; flower drain off (forward-back cycles 0)");
                        else if(!preloadFeedSeen) waitForBetaPark(now,"No preload feed with launcher turning; keep intake off");
                        else if(config.parkEnabled()&&remaining<collectionParkReserve+pickupTripSeconds)
                            waitForBetaPark(now,"Too late for pickup and park; clear preloads here");
                        else outbound(now,"First feed duration complete");
                    }
                    else if(collectionKind!=null) waitForBetaPark(now,"Shot complete");
                    else park(now,firstWindow?"No first-shot feed before window ended":"Shot complete");
                    break;
                }
                if(run==Run.SHOT_ONLY&&!volleyStarted&&remaining<=parkReserve+requested+MAX_LOOP_GAP_S) {
                    park(now,"Insufficient time for full volley before departure");
                    break;
                }
                o.launcher=config.v[6];
                // After feed starts, finish the volley through camera changes and flywheel dips.
                boolean poseForFeed=settled||(mustShoot()&&departed&&now-phaseAt>1.0);
                // Primary first volley (v54): its cell starts UP and nothing may stop it, so a launcher
                // that never reads 96 % still feeds after the normal spin-up time.
                boolean primaryFirst=mustShoot()&&!config.secondary&&phase==Phase.FIRST;
                boolean speedOk=readySpeed||steadySpeed||(primaryFirst&&now-phaseAt>=PollenConfig.LAUNCHER_SPINUP_SECONDS);
                o.feed=volleyStarted||(poseForFeed&&speedOk&&(!checksHive||hiveUpLatched));
                if(o.feed&&!volleyStarted) { volleyX=x; volleyY=y; volleyH=h; }
                if(o.feed) {
                    // Paced feed (off at 0 %): hold the agitator while the launcher recovers from a ball.
                    double pause=config.feedPauseFraction();
                    if(pause<=0||readySpeed) feedPaused=false;
                    else if(velocity<config.v[6]*pause) feedPaused=true;
                    o.agitator=feedPaused?0:config.v[12]; wasFeeding=true;
                    if(phase==Phase.FIRST&&o.agitator>0&&velocity>0) preloadFeedSeen=true;
                    if(feedPaused) decision+=" feed_paused=true";
                }
                if(o.feed) reason=checksHive?"Feeding: hive UP latched"
                        :phase==Phase.SECOND?"Feeding return volley: cell already UP, no camera wait":"Feeding primary preload";
                else if(!settled) reason="Not settled at shooting pose";
                else if(!readySpeed) reason="Waiting for measured launcher speed";
                else reason=hiveReady?"Timing confirmed hive UP":hive.reason;
                break;
            case FLOWER: case GARDEN:
                if(collection!=null) {
                    PollenCollectionSequence.Output c=collection.tick(now,x,y,h,odometryReady,remaining-parkReserve);
                    motionPhase=c.phase;
                    if(c.note!=null) decision+=" "+c.note;
                    if(c.contactLimit!=null) decision+=" CONTACT LIMIT: "+c.contactLimit;
                    if(!c.done&&c.fault==null) {
                        o.forward=c.forward; o.strafe=c.strafe; o.turn=c.turn;
                        if(config.v[0]!=1) {
                            o.intake=c.intake; o.drainerDown=c.drainerDown;
                            // v73: as in TeleOp, pull balls on from the intake. With the agitator off they
                            // piled up there and locked the intake (2026-12-11).
                            if(c.intake>0&&velocity<FLYWHEEL_SLOW_TPS) o.agitator=PollenConfig.AGITATOR_INTAKE_POWER;
                        }
                        break;
                    }
                    PollenHiveRoute.Node[] home=homeLegs(x,y,h);
                    if(home==null) { parkNow(now,"No room to turn back to the shot spot",x,y,h); break; }
                    returnToShot(now,home,c.done?"Collection complete":c.fault);
                    if(c.done&&config.flower) intakeUntil=now+config.collectionSettings().get("hold");
                    if(!config.angled||!config.flower||c.fault!=null) break;
                    // The angled flower modes start the return on the same tick as scoop up and spin-up.
                }
                // Garden + Return uses the same motion path for its standalone route.
            case TO_SHOT: case OUTBOUND: case RETURN: case ROOM: case PARK:
                // The nudge is one short leg; if it cannot finish quickly, skip the volley and park as before.
                if(phase==Phase.RETURN&&nudged&&now-phaseAt>1.5) {
                    if(mustShoot()) {
                        reason=String.format(Locale.US,"Return nudge did not reach the spot; shooting from %.2f in off",distanceFromShot);
                        settledAt=Double.NaN; enter(Phase.SECOND,now);
                    } else waitForBetaPark(now,"Return nudge did not reach the shot spot; second shot skipped");
                    break;
                }
                if((phase==Phase.RETURN||phase==Phase.TO_SHOT)&&atShotPosition&&headingNeedsCorrection) {
                    alignForReturnShot(now,headingError);
                    break;
                }
                if(now<parkRetryAt) { motionPhase="WAIT TO RETRY"; break; }
                PollenHiveMotion.Output m=motion.tick(now,x,y,h); weakDrive|=motion.stoppedShort()&&!nudged; motionPhase=m.phase; decision+=" "+m.detail;
                if(m.fault!=null) {
                    // Primary (v54): never lose the first volley; shoot from wherever the drive stopped.
                    if(phase==Phase.TO_SHOT&&mustShoot()&&!config.secondary) {
                        reason="Drive to the shot spot failed ("+m.fault+"); shooting from here";
                        aimGivenUp=true; settledAt=Double.NaN; enter(Phase.FIRST,now);
                        break;
                    }
                    if(phase==Phase.TO_SHOT&&mustShoot()&&legRetries>0&&distanceFromShot<=MUST_SHOOT_ALIGN_IN) {
                        // Secondary (v82): close enough to aim and shoot. It still waits for its cell to be UP.
                        reason=String.format(Locale.US,"Held %.2f in off the shot spot; shooting from here",distanceFromShot);
                        settledAt=Double.NaN; enter(Phase.SETTLE,now);
                        break;
                    }
                    if(!match) return stop(m.fault);
                    motionFailed(now,m.fault,x,y,h);
                    break;
                }
                if(match&&(phase==Phase.RETURN||phase==Phase.PARK)&&!m.done&&m.turnStuckSeconds>=LEAVE_TURN_S
                        &&turnIsStuck(now,m,x,y,h)) break;
                if(m.done) {
                    if(phase==Phase.OUTBOUND) {
                        // Long clear-out or short route: wait here with the drainer up. No coast delay.
                        if(now<clearOutUntil) { motionPhase="WAIT FOR CLEAR-OUT"; break; }
                        // v58: collect at the turned heading (intake toward the end wall), PollenFacing.
                        PollenHiveSettings.Values tuning=config.collectionSettings();
                        if(config.flower) tuning.v[tuning.index("hold")]=0; // v73: done on the way back, see intakeUntil
                        collection=new PollenCollectionSequence(collectionKind,tuning,x,y,config.collectHeading());
                        enter(config.flower?Phase.FLOWER:Phase.GARDEN,now);
                    } else if(phase==Phase.GARDEN||phase==Phase.RETURN||phase==Phase.TO_SHOT) {
                        enter(Phase.SETTLE,now); hive.reset(); settledAt=Double.NaN;
                    }
                    else if(phase==Phase.ROOM) {
                        enter(Phase.WAIT,now);
                        double reserve=config.cornerParkReserve(x,y);
                        reason=String.format(Locale.US,"In the corner; park with %.2f s left",reserve);
                        // Late arrival: park on this same tick rather than one loop later.
                        if(remaining<=reserve) park(now,"Reached the corner late: park now");
                    }
                    else return stop("Finished departure");
                } else {
                    o.forward=m.forward; o.strafe=m.strafe; o.turn=m.turn;
                    if(m.collect&&config.v[0]!=1) o.intake=1;
                }
                break;
            case WAIT:
                // Sit still in the corner, out of the hero's way, until park time.
                if(remaining<=config.cornerParkReserve(x,y))
                    park(now,String.format(Locale.US,"%.1f s left: park",remaining));
                break;
            case SETTLE:
                if(collectionKind!=null&&headingNeedsCorrection&&!aimGivenUp
                        &&(atShotPosition||(mustShoot()&&distanceFromShot<=MUST_SHOOT_ALIGN_IN))) {
                    alignForReturnShot(now,headingError);
                } else if(settled) {
                    if(run==Run.GARDEN_RETURN) return stop("Garden returned and settled at S");
                    enter(firstShotDone||!angledStart()?Phase.SECOND:Phase.FIRST,now);
                }
                else if(mustShoot()&&now-phaseAt>1.5) {
                    reason=String.format(Locale.US,"Not settled after 1.5 s, %.2f in from the spot; shooting anyway",distanceFromShot);
                    enter(firstShotDone||!angledStart()?Phase.SECOND:Phase.FIRST,now);
                }
                else if(!firstShotDone&&angledStart()&&now-phaseAt>1.5)
                    skipAngledPreload(now,"Shot spot did not settle; first shot skipped");
                // Fast mode: stopped just off the spot (0.5-3 in). One short leg back instead of losing the volley.
                else if(config.fast&&!nudged&&collectionKind!=null&&!atShotPosition&&distanceFromShot<=3
                        &&speed<=1.5&&now-phaseAt>=.3) {
                    nudged=true;
                    motion=new PollenHiveMotion(new PollenHiveRoute.Node[]{config.returnNudge()});
                    reason=String.format(Locale.US,"Stopped %.2f in off the shot spot; nudging back",distanceFromShot);
                    enter(Phase.RETURN,now);
                }
                // Off the shot pose: skip the second shot but still park (park() stops in practice runs).
                else if(now-phaseAt>1.5) {
                    if(collectionKind!=null) waitForBetaPark(now,"Return pose did not settle; second shot skipped");
                    else park(now,"Return pose did not settle; second shot skipped");
                }
                break;
            case ALIGN_SHOT:
                if(mustShoot()&&(distanceFromShot>MUST_SHOOT_ALIGN_IN||now>alignUntil)) {
                    aimGivenUp=true; settledAt=Double.NaN;
                    reason=String.format(Locale.US,"Aim turn incomplete (%.1f deg off); shooting anyway",headingError);
                    enter(firstShotDone||!angledStart()?Phase.SECOND:Phase.FIRST,now);
                } else if(!mustShoot()&&(distanceFromShot>1||now>alignUntil)) { // a match auto that slid 1-3 in keeps aiming
                    if(!firstShotDone&&angledStart()) skipAngledPreload(now,"Aim turn failed; first shot skipped");
                    else waitForBetaPark(now,"Return heading correction failed; second shot skipped");
                } else if(Math.abs(headingError)<=RETURN_ALIGNMENT_DEG&&omega<=Math.toRadians(10)) {
                    settledAt=Double.NaN;
                    reason="Heading corrected; settling for return shot";
                    enter(Phase.SETTLE,now);
                } else {
                    o.turn=PollenOdometryDrive.turnPower(shotH,config.v[8],h,turnRate,RETURN_ALIGNMENT_DEG);
                }
                break;
            default: break;
        }
        if(collectionKind!=null&&config.v[0]!=1&&(phase==Phase.TO_SHOT||phase==Phase.RETURN||phase==Phase.SETTLE||phase==Phase.ALIGN_SHOT||phase==Phase.SECOND))
            o.launcher=config.v[6];
        if(phase!=Phase.DONE) {
            applyClearOut(o,now);
            // Four preloads or a full TeleOp load may be aboard. Avoid picking up a fifth on
            // a drive, turn or park. Preserve stationary feed assist and the collection command.
            if(collectionKind!=null) {
                if(o.feed&&o.agitator>0&&velocity>0) o.intake=1;
                if(phase==Phase.RETURN&&now<intakeUntil&&config.v[0]!=1) o.intake=1;
                if(phase==Phase.PARK&&config.parkIntake()&&config.v[0]!=1) {
                    o.intake=PollenConfig.PARK_INTAKE_POWER;
                    // As when collecting: never push balls into a flywheel that is still turning.
                    if(velocity<FLYWHEEL_SLOW_TPS) o.agitator=PollenConfig.PARK_AGITATOR_POWER;
                }
            } else if(config.v[0]!=1)
                o.intake=PollenConfig.autoIntakePower(o.forward,o.strafe,o.turn,
                        o.feed||now<clearOutUntil||o.intake!=0);
        }
        if(o.launcher>0) {
            // A single zero tick between phases is not a new spin-up.
            if(Double.isNaN(launcherOnAt)||now-launcherLastOn>MAX_LOOP_GAP_S) launcherOnAt=now;
            launcherLastOn=now;
        }
        // Collecting always wins: the garden needs the drainer fully up, the flower fully down.
        // v72: the flower modes turn around close to the flower, so the drainer stays fully up on the way
        // there and only comes down once the robot is at the flower lineup spot.
        o.drainerShoot=o.launcher>0&&phase!=Phase.GARDEN&&phase!=Phase.FLOWER
                &&!(phase==Phase.OUTBOUND&&config.flower);
        o.finished=phase==Phase.DONE;
        o.phase=phase+((phase==Phase.TO_SHOT||phase==Phase.OUTBOUND||phase==Phase.GARDEN||phase==Phase.FLOWER
                ||phase==Phase.RETURN||phase==Phase.ROOM||phase==Phase.PARK)?": "+motionPhase:"");
        o.reason=reason; o.decision=decision;
        return o;
    }
    /** Clear-out: after a match volley, the agitator keeps delivering and the launcher keeps
     * shooting for the same set seconds, so the robot is empty before it collects again. Both stop
     * on the same tick, so the agitator never pushes a ball into a stopped launcher. Only the
     * agitator and launcher are set here. Clear-out does not run the pickup roller. */
    private void startClearOut(double now) {
        if(config.v[0]==1) return;
        clearOutUntil=now+config.clearOutSeconds();
    }
    private void endClearOut() { clearOutUntil=Double.NEGATIVE_INFINITY; }
    private void applyClearOut(Output o,double now) {
        if(now>=clearOutUntil) return;
        o.agitator=Math.max(o.agitator,config.v[12]);
        o.launcher=Math.max(o.launcher,config.v[6]);
        decision+=String.format(Locale.US," clear_out_s_left=%.2f",clearOutUntil-now);
    }
    private void alignForReturnShot(double now,double headingError) {
        alignUntil=now+PollenOdometryDrive.turnTimeoutSeconds(Math.abs(headingError),config.v[8]);
        reason=String.format(Locale.US,"Correcting heading to %.1f degrees",Math.toDegrees(shotH));
        enter(Phase.ALIGN_SHOT,now);
    }
    /** The agitator meters balls into the flywheel. Stop both shooting outputs on the
     * transition tick, then drive/collect without waiting for flywheel spin-down. */
    private void garden(double now,String why) {
        double need=PollenHiveRoute.planned(config.garden())+2;
        if(27-(now-began)<need) { park(now,"Garden skipped: not enough estimated cycle time"); return; }
        reason=why+"; garden cycle budget passed";
        motion=new PollenHiveMotion(config.garden()); enter(Phase.GARDEN,now);
    }
    private void skipAngledPreload(double now,String why) {
        // The preloads are still aboard. Neither role should go collect.
        waitForBetaPark(now,why);
    }
    private void outbound(double now,String why) {
        firstShotDone=true;
        reason=why+"; starting collection trip";
        motion=new PollenHiveMotion(config.collectionOutbound());
        enter(Phase.OUTBOUND,now);
    }
    private void returnToShot(double now,PollenHiveRoute.Node[] home,String why) {
        reason=why+"; returning to shooting position";
        collection=null;
        motion=new PollenHiveMotion(home);
        enter(Phase.RETURN,now);
    }
    private void enter(Phase p,double now) {
        phase=p;
        if(p==Phase.TO_SHOT||p==Phase.RETURN) aimGivenUp=reaimed=false; // a new approach gets its own aim turn
        if(p==Phase.TO_SHOT||p==Phase.OUTBOUND||p==Phase.RETURN) legRetries=0;
        if(p==Phase.TO_SHOT||p==Phase.OUTBOUND||p==Phase.GARDEN||p==Phase.ROOM||p==Phase.WAIT||p==Phase.PARK) departed=true;
        motionPhase="";
        phaseAt=now;
        feedSeconds=0;
        wasFeeding=false;
        hiveUpSince=Double.NaN;
        hiveUpLatched=false;
    }
    /** Seconds kept free before 27 s for leaving the shooting spot: the park route, or for make
     * room the corner route plus the late-park time. Practice runs never leave, so 0. */
    private double departureReserve() {
        if(!config.makeRoom||run!=Run.MATCH) return 0;
        return config.cornerDepartureReserve();
    }
    private void waitForBetaPark(double now,String why) {
        if(!config.parkEnabled()) { stop(why); return; }
        reason=why+"; waiting for park deadline";
        enter(Phase.PARK_WAIT,now);
    }
    /** Legs back to the shot spot, or null when there is no room to turn around on the way. */
    private PollenHiveRoute.Node[] homeLegs(double x,double y,double h) {
        try { return config.collectionReturn(x,y,h); } catch(IllegalArgumentException noRoom) { return null; }
    }
    /** A stalled loop or a missing position: the current leg and collection step go on afterwards. */
    private void skipTime(double seconds) {
        if(motion!=null) motion.skip(seconds);
        if(collection!=null) collection.skip(seconds);
    }
    /** v62 match rule: a leg that fails (blocked, timed out) never ends the auto. Try it once more,
     * then give up the trip and park. A failed PARK leg waits a moment and tries again, gentler,
     * until time runs out; a park turn that fails twice is skipped and the robot parks crooked. */
    private void motionFailed(double now,String fault,double x,double y,double h) {
        PollenHiveRoute.Node[] left=motion.remaining();
        boolean toSpot=left.length>0&&!left[0].turn&&atSpot(left[0]);
        if(phase!=Phase.PARK) {
            if(legRetries++<1) {
                reason=fault+"; trying this leg again";
                motion=new PollenHiveMotion(left);
            } else {
                spotBlocked|=toSpot;
                parkNow(now,fault+" twice; parking",x,y,h);
            }
            return;
        }
        // v82: something is in the way of a waypoint. Parking does not need it: go on to the next one.
        boolean second=++parkRetries>=2;
        if(left.length>1&&!left[0].turn) {
            PollenHiveRoute.Node[] next=Arrays.copyOfRange(left,1,left.length);
            if(toSpot||(second&&config.pathClear(next,x,y))) { spotBlocked|=toSpot; left=next; }
        }
        if(second&&left.length>0&&!left[0].turn) left=sidestep(left,x,y,h);
        if(second&&left.length>0&&left[0].turn) left=PollenHiveRoute.atHeading(left,h);
        motion=new PollenHiveMotion(PollenHiveRoute.limitPower(left,PARK_RETRY_POWER)).parking();
        parkRetryAt=now+PARK_RETRY_WAIT_S;
        reason=fault+" while parking; retry "+parkRetries;
    }
    /** v81: see LEAVE_TURN_S. Only the next leg keeps the current heading; the ones after it straighten up. */
    private boolean turnIsStuck(double now,PollenHiveMotion.Output m,double x,double y,double h) {
        PollenHiveRoute.Node[] left=motion.remaining();
        double off=Math.abs(Math.toDegrees(PollenOdometryDrive.wrap(h-left[0].h)));
        if(off>LEAVE_TURN_MAX_DEG) {
            if(m.turnStuckSeconds<RETRY_TURN_S) return false;
            motionFailed(now,m.phase+" blocked",x,y,h);
            return true;
        }
        leftTurn=true;
        reason=String.format(Locale.US,"%s blocked %.1f deg short; driving off at this heading",m.phase,off);
        motion=new PollenHiveMotion(keepHeading(Arrays.copyOfRange(left,1,left.length),h));
        if(phase==Phase.PARK) motion.parking();
        return true;
    }
    private static PollenHiveRoute.Node[] keepHeading(PollenHiveRoute.Node[] legs,double h) {
        if(legs.length==0||legs[0].turn) return legs;
        PollenHiveRoute.Node[] out=legs.clone();
        out[0]=PollenHiveRoute.atHeading(new PollenHiveRoute.Node[]{legs[0]},h)[0];
        return out;
    }
    /** Park now from wherever the robot is. Also used by the OpMode after repeated errors. */
    void parkNow(double now,String why,double x,double y,double h) {
        if(collectionKind==null||phase==Phase.DONE||phase==Phase.PARK) return;
        if(!config.parkEnabled()) { stop(why); return; }
        startBetaPark(now,why,parkApproach(MUST_SHOOT_ALIGN_IN,x,y,h),x,y,h);
    }
    static final double SIDESTEP_IN = 10, WEAK_DRIVE_S_PER_LEG = .5;
    /** v82: still blocked, so go around: first move to one side, then try the other side,
     * then each side with a step back. Each retry starts with the next choice; only clear paths are driven. */
    private PollenHiveRoute.Node[] sidestep(PollenHiveRoute.Node[] legs,double x,double y,double h) {
        PollenHiveRoute.Node n=legs[0];
        double d=Math.hypot(n.x-x,n.y-y);
        if(d<PollenHiveMotion.NEARLY_THERE_IN) return legs;
        for(int i=0;i<4;i++) {
            int choice=(parkRetries+i)%4;
            double back=choice<2?SIDESTEP_IN/d:0, side=(choice%2==0?1:-1)*SIDESTEP_IN/d;
            PollenHiveRoute.Node[] out=new PollenHiveRoute.Node[legs.length+1];
            System.arraycopy(legs,0,out,1,legs.length);
            out[0]=new PollenHiveRoute.Node("SIDESTEP",x-(n.y-y)*side-(n.x-x)*back,y+(n.x-x)*side-(n.y-y)*back,Math.toDegrees(h),n.power,false,false,0);
            if(config.pathClear(out,x,y)) return out;
        }
        return legs;
    }
    private boolean atSpot(PollenHiveRoute.Node n) { return Math.hypot(n.x-shotX,n.y-shotY)<.1; }
    /** Legs to drive before the park route, which starts at the shot spot; null = park straight from here.
     * v82: missing the spot never costs the park, so a spot that cannot be reached is left out. */
    private PollenHiveRoute.Node[] parkApproach(double nearSpot,double x,double y,double h) {
        if(!firstShotDone||Math.hypot(x-shotX,y-shotY)<=nearSpot) return null;
        PollenHiveRoute.Node[] left=motion==null?new PollenHiveRoute.Node[0]:motion.remaining();
        // Already returning: finish the legs left, never rebuild the return from the collection site.
        if(phase==Phase.OUTBOUND&&left.length>0&&atSpot(left[0])) return null; // it never left for the collection
        PollenHiveRoute.Node[] legs=phase==Phase.RETURN&&motion!=null?left:homeLegs(x,y,h);
        if(legs!=null&&spotBlocked&&legs.length>0&&atSpot(legs[legs.length-1])) legs=Arrays.copyOf(legs,legs.length-1);
        return legs==null||legs.length==0?null:legs;
    }
    private void startBetaPark(double now,String why,PollenHiveRoute.Node[] approach,double x,double y,double h) {
        PollenHiveRoute.Node[] route=config.collectionPark();
        if(approach!=null) {
            PollenHiveRoute.Node[] combined=Arrays.copyOf(approach,approach.length+route.length);
            System.arraycopy(route,0,combined,approach.length,route.length);
            route=combined;
        }
        // Interrupted part way through a turnaround: face the hive again where there is room.
        boolean turns=false;
        for(PollenHiveRoute.Node n:route) turns|=n.turn;
        // v81: a ball just stopped this turn. Get away from it first; do not try the same turn again.
        if(leftTurn&&!turns&&approach!=null&&Math.abs(PollenOdometryDrive.wrap(h))<=Math.toRadians(LEAVE_TURN_MAX_DEG))
            route=keepHeading(route,h);
        else if(!turns&&Math.abs(PollenOdometryDrive.wrap(h))>Math.toRadians(TURN_BEFORE_PARK_DEG))
            route=config.turnFirst(route,x,y,h);
        collection=null;
        endClearOut(); // the park deadline wins over clearing
        reason=why;
        motion=new PollenHiveMotion(route).parking();
        enter(Phase.PARK,now);
    }
    private void park(double now,String why) {
        if(run!=Run.MATCH) { stop(why); return; }
        endClearOut();
        if(config.makeRoom&&phase!=Phase.WAIT) {
            // Make room: get out of the hero's way first; WAIT parks with the set seconds left.
            reason=why+"; making room in the corner"; motion=new PollenHiveMotion(config.corner()); enter(Phase.ROOM,now); return;
        }
        reason=why;
        motion=new PollenHiveMotion(config.makeRoom?config.cornerPark():config.collectionPark());
        enter(Phase.PARK,now);
    }
}
