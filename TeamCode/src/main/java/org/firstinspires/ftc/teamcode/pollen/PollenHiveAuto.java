package org.firstinspires.ftc.teamcode.pollen;

import java.util.Arrays;
import java.util.Locale;

/** Decide what to do on each loop. The OpMode reads sensors and applies these commands. */
public final class PollenHiveAuto {
    private static final double HIVE_UP_BEFORE_VOLLEY_S = 1.0;
    private static final double RETURN_ALIGNMENT_DEG = .75;

    /**
     * Match return volley: how far from the shot spot still counts as there (inches). 2026-11-21
     * v48-v50 primary angled returns stopped 0.40-0.65 in off, and the two past 0.5 in skipped a
     * loaded volley; 1 in keeps those shots. The first shot keeps 0.5 in.
     */
    static final double RETURN_SHOT_TOLERANCE_IN = 1.0;

    /**
     * Match modes always shoot once they reach the spot (v53): too many balls on board risks a
     * penalty. Within this distance the robot still turns to the aim first; further off it shoots
     * from where it stopped. Camera rules are unchanged: the primary's first volley never checks
     * (its cell starts UP); its return volley and the secondary preload need the cell UP.
     */
    static final double MUST_SHOOT_ALIGN_IN = 3.0;

    private static final double MAX_LOOP_GAP_S = 0.25;

    /**
     * v62: a match volley that waits for launcher speed also starts once the launcher has been on
     * for the normal spin-up time and holds this fraction of its target. On 2026-12-11 (11.7 V) the
     * weighted wheel levelled off at 95 %, just under the 96 % "ready" speed, so the wait could
     * have lasted until park. The primary preload has its own spin-up timer fallback.
     */
    static final double STEADY_LAUNCHER_FRACTION = .90;

    /**
     * v81: on 2026-12-12 a ball stopped the turn away from the flower 6-8 degrees short, and the
     * robot pushed at it until 30 s. On the way home or to park, a turn stuck this long is left
     * unfinished: the robot drives off at the heading it has and straightens later. Further from
     * done than LEAVE_TURN_MAX_DEG, it uses the normal retries instead. Still facing the flower
     * (90) is fine: that is the drive out, backwards.
     */
    static final double LEAVE_TURN_S = .6, LEAVE_TURN_MAX_DEG = 100, RETRY_TURN_S = 1;

    static final double TURN_BEFORE_PARK_DEG = 30, PARK_RETRY_WAIT_S = .5, PARK_RETRY_POWER = .6;

    public enum Run {
        MATCH,
        SHOT_ONLY
    }

    // Follow the normal trip from top to bottom. A deadline can jump straight to PARK.
    public enum Phase {
        DELAY,
        TO_SHOT,
        FIRST,
        OUTBOUND,
        FLOWER,
        RETURN,
        SECOND,
        ALIGN_SHOT,
        SETTLE,
        PARK_WAIT,
        PARK,
        DONE
    }

    public static final class Output {
        public double forward, strafe, turn, launcher, intake, agitator;
        public boolean finished,
                feed,
                drainerDown,
                drainerShoot; // drainerShoot (v63): partly down, out of the shot's way
        public String phase, reason, decision;
    }

    private final PollenHiveRoute config;
    private final Run run;
    private final IsHiveReadyForShot hive;
    private final boolean match;
    private final double collectionEstimate, collectionParkReserve, pickupTripSeconds;
    private final int cutoffSeconds;

    /** Shooting pose: the start, or the angled mode's spot and aim heading (inches, radians). */
    private final double shotX, shotY, shotH;

    /** The first volley is over (or skipped); before that, angled SETTLE leads to FIRST. */
    private boolean firstShotDone;

    // An encoder reading and feed command cannot count balls, but zero of either is a warning.
    private boolean preloadFeedSeen;
    private boolean drainerFailed;
    private Phase phase = Phase.DELAY;
    private PollenHiveMotion motion;
    private PollenCollectionSequence collection;
    private double began,
            phaseAt,
            previous = Double.NaN,
            feedSeconds,
            settledAt = Double.NaN,
            px,
            py,
            ph;
    private double hiveUpSince = Double.NaN;

    /** v73: the intake finishes pulling in balls until then, while the robot already turns back. */
    private double intakeUntil = Double.NEGATIVE_INFINITY;

    /** v73: the gentle agitator during collection waits until the flywheel is slower than this. */
    private static final double FLYWHEEL_SLOW_TPS = 300;

    private double alignUntil;

    /** Clear-out after a volley: agitator and launcher keep running until this time. */
    private double clearOutUntil = Double.NEGATIVE_INFINITY;

    private boolean started, wasFeeding, departed, hiveUpLatched;
    private boolean feedPaused;

    /** Primary: the aim turn gave up for this approach, so shoot from the current heading. */
    private boolean aimGivenUp;

    /** Where the current volley started: the motion check measures from here (v53). */
    private double volleyX, volleyY, volleyH;

    private String reason = "", motionPhase = "", decision = "before first tick";
    // v62: a match auto never quits while it can still drive. See motionFailed().
    private int legRetries, parkRetries;
    private double parkRetryAt = Double.NEGATIVE_INFINITY;
    private boolean reaimed, havePose, leftTurn, spotBlocked, weakDrive;
    private double launcherOnAt = Double.NaN, launcherLastOn = Double.NEGATIVE_INFINITY;

    public PollenHiveAuto(PollenHiveRoute config, IsHiveReadyForShot hive) {
        this(config, hive, Run.MATCH);
    }

    public PollenHiveAuto(PollenHiveRoute config, IsHiveReadyForShot hive, Run run) {
        this.config = config;
        this.hive = hive;
        this.run = run;
        match = run == Run.MATCH;
        config.validateForStart(match);
        pickupTripSeconds = !match ? 0 : config.pickupTripSeconds();
        collectionEstimate = !match ? 0 : config.collectionEstimate();
        collectionParkReserve = !match ? 0 : config.collectionParkSeconds() + config.parkMargin();
        cutoffSeconds = !match ? 27 : 30;
        shotX = match ? config.shotX() : 0;
        shotY = match ? config.shotY() : 0;
        shotH = match ? config.shotHeading() : 0;
    }

    public void start(double now) {
        start(now, now);
    }

    void start(double now, double timerStart) {
        began = timerStart;
        phaseAt = previous = now;
        started = true;
        hive.reset();
    }

    /** Secondary waits on the opening shot. Primary waits on the return shot. */
    boolean checksHive() {
        return config.secondary ? phase == Phase.FIRST : phase == Phase.SECOND;
    }

    public Output stop(String why) {
        phase = Phase.DONE;
        reason = why;
        wasFeeding = false;
        endClearOut();
        return zero();
    }

    private Output zero() {
        Output o = new Output();
        o.phase = phase.toString();
        o.reason = reason;
        o.decision = decision;
        o.finished = phase == Phase.DONE;
        return o;
    }

    public Output tick(
            double now,
            IsHiveReadyForShot.Frame frame,
            double x,
            double y,
            double h,
            double velocity,
            boolean odometryReady) {
        if (!started) return stop("Not started");
        if (phase == Phase.DONE) return zero();
        double dt = now - previous;
        previous = now;
        decision =
                String.format(
                        Locale.US,
                        "evaluated=%s dt=%.4f odometry_ready=%s launcher_tps=%.2f",
                        phase,
                        dt,
                        odometryReady,
                        velocity);
        if (!Double.isFinite(now) || dt < 0 || (!match && dt > MAX_LOOP_GAP_S))
            return stop("Control loop stalled/invalid clock");
        if (dt > MAX_LOOP_GAP_S) {
            skipTime(dt);
            decision += " loop_gap_resumed=true";
        }
        if (now - began >= cutoffSeconds)
            return stop(
                    !match
                            ? "27 second cutoff"
                            : "30 second cutoff during "
                                    + phase
                                    + (motionPhase.isEmpty() ? "" : ": " + motionPhase));
        boolean poseGood =
                odometryReady && Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(h);
        if (!match && (!poseGood || !Double.isFinite(velocity)))
            return stop("Invalid odometry/launcher reading");
        if (!Double.isFinite(velocity)) velocity = 0;
        if (!poseGood) {
            if (wasFeeding && havePose) {
                x = px;
                y = py;
                h = ph;
            } // a standing volley does not need odometry
            else {
                // Never drive blind: stand still, and carry on where we were when the position
                // returns.
                if (dt <= MAX_LOOP_GAP_S) skipTime(dt);
                phaseAt += dt;
                alignUntil += dt;
                Output hold = zero();
                hold.reason = "No position from the Pinpoint; standing still until it returns";
                return hold;
            }
        }
        return new Step(now, dt, x, y, h, velocity).decide(frame, poseGood);
    }

    /** Observations for ONE pass through the loop. Only the controller remembers past passes. */
    private final class Step {
        final double now, dt, x, y, h, velocity;
        final double remaining, distanceFromShot, headingError, speed, turnRate, omega;
        final boolean atShotPosition, headingNeedsCorrection, atPose;
        boolean volleyStarted, readySpeed, steadySpeed, settled, hiveReady, idle;
        double parkReserve, requested;

        Step(double now, double dt, double x, double y, double h, double velocity) {
            this.now = now;
            this.dt = dt;
            this.x = x;
            this.y = y;
            this.h = h;
            this.velocity = velocity;
            remaining = cutoffSeconds - (now - began);
            havePose = true;
            volleyStarted = wasFeeding;
            if (volleyStarted) feedSeconds += dt;
            wasFeeding = false;
            distanceFromShot = Math.hypot(x - shotX, y - shotY);
            headingError = Math.toDegrees(PollenOdometryDrive.wrap(h - shotH));
            atShotPosition =
                    distanceFromShot
                            <= (match && firstShotDone
                                    ? RETURN_SHOT_TOLERANCE_IN
                                    : PollenOdometryDrive.POSITION_TOLERANCE_IN);
            headingNeedsCorrection =
                    Math.abs(headingError) > PollenOdometryDrive.HEADING_TOLERANCE_DEG;
            atPose = atShotPosition && !headingNeedsCorrection;
            speed = dt > 0 ? Math.hypot(x - px, y - py) / dt : Double.POSITIVE_INFINITY;
            turnRate = dt > 0 ? PollenOdometryDrive.wrap(h - ph) / dt : Double.POSITIVE_INFINITY;
            omega = Math.abs(turnRate);
            px = x;
            py = y;
            ph = h;
        }

        Output decide(IsHiveReadyForShot.Frame frame, boolean poseGood) {
            checkForBump();
            if (phase == Phase.DONE) return zero();
            leaveTimeToPark();
            checkShot(frame);
            recordDecision();
            Output o = zero();
            act(o);
            if (phase == Phase.DONE) return zero();
            applyMechanisms(o, now, velocity);
            // A standing volley may finish on the last good pose. Never use it to drive.
            if (!poseGood) o.forward = o.strafe = o.turn = 0;
            o.finished = phase == Phase.DONE;
            o.phase =
                    phase
                            + ((phase == Phase.TO_SHOT
                                            || phase == Phase.OUTBOUND
                                            || phase == Phase.FLOWER
                                            || phase == Phase.RETURN
                                            || phase == Phase.PARK)
                                    ? ": " + motionPhase
                                    : "");
            o.reason = reason;
            o.decision = decision;
            return o;
        }

        private void checkForBump() {
            // Keep the shooting motion check ahead of any deadline-driven departure.
            // Angled: before it leaves for its spot, the robot should still be at the start.
            boolean atStartCheck = !departed && match;
            // During a volley, measure from where it started: a primary may shoot from off the
            // spot.
            double fromCheck =
                    atStartCheck
                            ? Math.hypot(x, y)
                            : volleyStarted
                                    ? Math.hypot(x - volleyX, y - volleyY)
                                    : distanceFromShot;
            double headingCheck =
                    atStartCheck
                            ? Math.toDegrees(PollenOdometryDrive.wrap(h))
                            : volleyStarted
                                    ? Math.toDegrees(PollenOdometryDrive.wrap(h - volleyH))
                                    : headingError;
            if ((!departed || volleyStarted) && (fromCheck > 2 || Math.abs(headingCheck) > 10)) {
                if (!match) {
                    stop(
                            "Unexpected motion at shooting start (>2 in or >10 deg); inspect"
                                    + " drive/mapping/odometry");
                    return;
                }
                // Bumped. Aim again once per volley where there is an aim turn, otherwise shoot
                // from
                // here.
                departed = true;
                if (volleyStarted) {
                    if (!reaimed) {
                        reaimed = true;
                        volleyStarted = false;
                        alignForReturnShot(now, headingError);
                        reason = "Bumped during the volley; aiming again";
                    } else {
                        volleyX = x;
                        volleyY = y;
                        volleyH = h;
                    }
                }
            }
        }

        private void leaveTimeToPark() {
            // Waiting for a tip with no UP evidence is idle. Once UP is being confirmed,
            // allow the normal latch to complete. Never cut a live feed or clear-out for idle time.
            readySpeed = velocity >= config.launcherSpeed() * PollenConfig.LAUNCHER_READY_FRACTION;
            steadySpeed =
                    match
                            && velocity >= config.launcherSpeed() * STEADY_LAUNCHER_FRACTION
                            && now - launcherOnAt >= PollenConfig.LAUNCHER_SPINUP_SECONDS;
            boolean waitingForSpeed =
                    (phase == Phase.FIRST || phase == Phase.SECOND)
                            && !readySpeed
                            && !steadySpeed
                            && now - phaseAt >= PollenConfig.LAUNCHER_SPINUP_SECONDS;
            idle =
                    match
                            && !volleyStarted
                            && now >= clearOutUntil
                            && (phase == Phase.PARK_WAIT
                                    || waitingForSpeed
                                    || (checksHive() && !hive.isHiveReadyForShot(now)));

            parkReserve = checkParkDeadline(now, remaining, idle, x, y, h);
            if (phase == Phase.PARK) volleyStarted = false;
        }

        private void checkShot(IsHiveReadyForShot.Frame frame) {
            // At the spot: stopped is enough; it shoots from wherever the approach ended.
            boolean poseOk =
                    atPose
                            || (match
                                    && departed
                                    && (phase == Phase.SETTLE
                                            || phase == Phase.FIRST
                                            || phase == Phase.SECOND));
            if (poseOk && speed <= 1.5 && omega <= Math.toRadians(10)) {
                if (Double.isNaN(settledAt)) settledAt = now;
            } else settledAt = Double.NaN;
            settled = Double.isFinite(settledAt) && now - settledAt >= .3;
            hiveReady = checkCell(frame, now, settled, volleyStarted);
            requested = config.feedDuration(phase == Phase.SECOND, match);
        }

        private void recordDecision() {
            boolean checksHive = checksHive();
            double collectionNeed = collectionEstimate;
            // This describes the decision INPUTS, before any transition resets phase/feed timers.
            decision =
                    String.format(
                            Locale.US,
                            "evaluated=%s dt=%.4f phase_s=%.3f remaining_s=%.3f feed_s=%.3f"
                                    + " requested_s=%.3f park_reserve_s=%.3f collection_need_s=%.3f"
                                    + " at_pose=%s settled=%s speed_in_s=%.2f omega_deg_s=%.2f"
                                    + " speed_ready=%s hive_checked=%s hive_ready=%s hive_up_s=%.3f"
                                    + " hive_up_latched=%s",
                            phase,
                            dt,
                            now - phaseAt,
                            remaining,
                            feedSeconds,
                            requested,
                            parkReserve,
                            collectionNeed,
                            atPose,
                            settled,
                            speed,
                            Math.toDegrees(omega),
                            readySpeed,
                            checksHive,
                            hiveReady,
                            hiveReady && !Double.isNaN(hiveUpSince) ? now - hiveUpSince : 0,
                            hiveUpLatched);
            if (match) decision += idle ? " park_plan=idle" : " park_plan=working";
        }

        private void act(Output o) {
            switch (phase) {
                case DELAY:
                    beginRoute();
                    break;
                case FIRST:
                case SECOND:
                    shoot(o);
                    break;
                case FLOWER:
                    if (!collect(o, now, x, y, h, velocity)) break;
                // Start driving home while raising the scoop.
                case TO_SHOT:
                case OUTBOUND:
                case RETURN:
                case PARK:
                    followRoute(o);
                    break;
                case SETTLE:
                    settle();
                    break;
                case ALIGN_SHOT:
                    align(o);
                    break;
                case PARK_WAIT:
                    break; // leaveTimeToPark starts the drive when it is time.
                case DONE:
                    break;
            }
        }

        private void beginRoute() {
            if (now - phaseAt >= config.values.get("startDelay")) {
                if (match) {
                    reason =
                            String.format(
                                    Locale.US,
                                    "Driving to the angled shot spot (%.1f in away, %.1f in"
                                            + " left, aim %.1f deg)",
                                    shotX,
                                    shotY,
                                    Math.toDegrees(shotH));
                    motion = new PollenHiveMotion(config.toShot());
                    enter(Phase.TO_SHOT, now);
                } else enter(Phase.FIRST, now);
            }
        }

        private void shoot(Output o) {
            boolean checksHive = checksHive();
            if (match
                    && !volleyStarted
                    && !aimGivenUp
                    && atShotPosition
                    && headingNeedsCorrection) {
                alignForReturnShot(now, headingError);
                return;
            }
            boolean firstWindow =
                    !match
                            && !volleyStarted
                            && phase == Phase.FIRST
                            && !config.secondary
                            && now - phaseAt >= config.values.get("firstWindow");
            if (feedSeconds >= requested || firstWindow) {
                if (run == Run.SHOT_ONLY) {
                    stop(firstWindow ? "Shot window ended" : "Stationary shot complete");
                    return;
                }

                finishVolley(now, remaining);
                return;
            }
            if (run == Run.SHOT_ONLY
                    && !volleyStarted
                    && remaining <= parkReserve + requested + MAX_LOOP_GAP_S) {
                stop("Insufficient time for full stationary volley");
                return;
            }
            o.launcher = config.launcherSpeed();
            // After feed starts, finish the volley through camera changes and flywheel dips.
            boolean poseForFeed = settled || (match && departed && now - phaseAt > 1.0);
            // Primary first volley (v54): its cell starts UP and nothing may stop it, so a
            // launcher
            // that never reads 96 % still feeds after the normal spin-up time.
            boolean primaryFirst = match && !config.secondary && phase == Phase.FIRST;
            boolean speedOk =
                    readySpeed
                            || steadySpeed
                            || (primaryFirst
                                    && now - phaseAt >= PollenConfig.LAUNCHER_SPINUP_SECONDS);
            o.feed = volleyStarted || (poseForFeed && speedOk && (!checksHive || hiveUpLatched));
            if (o.feed && !volleyStarted) {
                volleyX = x;
                volleyY = y;
                volleyH = h;
            }
            if (o.feed) {
                // Paced feed (off at 0 %): hold the agitator while the launcher recovers from a
                // ball.
                double pause = config.feedPauseFraction();
                if (pause <= 0 || readySpeed) feedPaused = false;
                else if (velocity < config.launcherSpeed() * pause) feedPaused = true;
                o.agitator = feedPaused ? 0 : config.values.get("feedAgitator");
                wasFeeding = true;
                if (phase == Phase.FIRST && o.agitator > 0 && velocity > 0) preloadFeedSeen = true;
                if (feedPaused) decision += " feed_paused=true";
            }
            if (o.feed)
                reason =
                        checksHive
                                ? "Feeding: hive UP latched"
                                : phase == Phase.SECOND
                                        ? "Feeding return volley: cell already UP, no camera"
                                                + " wait"
                                        : "Feeding primary preload";
            else if (!settled) reason = "Not settled at shooting pose";
            else if (!readySpeed) reason = "Waiting for measured launcher speed";
            else reason = hiveReady ? "Timing confirmed hive UP" : hive.reason;
        }

        private void settle() {
            if (match
                    && headingNeedsCorrection
                    && !aimGivenUp
                    && (atShotPosition || (match && distanceFromShot <= MUST_SHOOT_ALIGN_IN))) {
                alignForReturnShot(now, headingError);
            } else if (settled) {
                enter(firstShotDone ? Phase.SECOND : Phase.FIRST, now);
            } else if (match && now - phaseAt > 1.5) {
                reason =
                        String.format(
                                Locale.US,
                                "Not settled after 1.5 s, %.2f in from the spot; shooting"
                                        + " anyway",
                                distanceFromShot);
                enter(firstShotDone ? Phase.SECOND : Phase.FIRST, now);
            }
        }

        private void align(Output o) {
            if (match && (distanceFromShot > MUST_SHOOT_ALIGN_IN || now > alignUntil)) {
                aimGivenUp = true;
                settledAt = Double.NaN;
                reason =
                        String.format(
                                Locale.US,
                                "Aim turn incomplete (%.1f deg off); shooting anyway",
                                headingError);
                enter(firstShotDone ? Phase.SECOND : Phase.FIRST, now);
            } else if (Math.abs(headingError) <= RETURN_ALIGNMENT_DEG
                    && omega <= Math.toRadians(10)) {
                settledAt = Double.NaN;
                reason = "Heading corrected; settling for return shot";
                enter(Phase.SETTLE, now);
            } else {
                o.turn =
                        PollenOdometryDrive.turnPower(
                                shotH, config.turnPower(), h, turnRate, RETURN_ALIGNMENT_DEG);
            }
        }

        private void followRoute(Output o) {
            if ((phase == Phase.RETURN || phase == Phase.TO_SHOT)
                    && atShotPosition
                    && headingNeedsCorrection) {
                alignForReturnShot(now, headingError);
                return;
            }
            if (now < parkRetryAt) {
                motionPhase = "WAIT TO RETRY";
                return;
            }
            PollenHiveMotion.Output m = motion.tick(now, x, y, h);
            weakDrive |= motion.stoppedShort();
            motionPhase = m.phase;
            decision += " " + m.detail;
            if (m.fault != null) {
                // Primary (v54): never lose the first volley; shoot from wherever the drive
                // stopped.
                if (phase == Phase.TO_SHOT && match && !config.secondary) {
                    reason = "Drive to the shot spot failed (" + m.fault + "); shooting from here";
                    aimGivenUp = true;
                    settledAt = Double.NaN;
                    enter(Phase.FIRST, now);
                    return;
                }
                if (phase == Phase.TO_SHOT
                        && match
                        && legRetries > 0
                        && distanceFromShot <= MUST_SHOOT_ALIGN_IN) {
                    // Secondary (v82): close enough to aim and shoot. It still waits for its cell
                    // to be
                    // UP.
                    reason =
                            String.format(
                                    Locale.US,
                                    "Held %.2f in off the shot spot; shooting from here",
                                    distanceFromShot);
                    settledAt = Double.NaN;
                    enter(Phase.SETTLE, now);
                    return;
                }
                motionFailed(now, m.fault, x, y, h);
                return;
            }
            if (match
                    && (phase == Phase.RETURN || phase == Phase.PARK)
                    && !m.done
                    && m.turnStuckSeconds >= LEAVE_TURN_S
                    && turnIsStuck(now, m, x, y, h)) return;
            if (m.done) {
                if (phase == Phase.OUTBOUND) {
                    // Long clear-out or short route: wait here with the drainer up. No coast delay.
                    if (now < clearOutUntil) {
                        motionPhase = "WAIT FOR CLEAR-OUT";
                        return;
                    }
                    // v58: collect at the turned heading (intake toward the end wall),
                    // PollenFacing.
                    PollenHiveSettings.Values tuning = config.collectionSettings();
                    tuning.set("hold", 0); // v73: done on the way back, see intakeUntil
                    collection =
                            new PollenCollectionSequence(
                                    config.plan.flower, tuning, x, y, config.collectHeading());
                    enter(Phase.FLOWER, now);
                } else if (phase == Phase.RETURN || phase == Phase.TO_SHOT) {
                    enter(Phase.SETTLE, now);
                    hive.reset();
                    settledAt = Double.NaN;
                } else stop("Finished departure");
            } else {
                o.forward = m.forward;
                o.strafe = m.strafe;
                o.turn = m.turn;
            }
        }
    }

    /** Reserve the drive to park before spending time on another attempt. */
    private double checkParkDeadline(
            double now, double remaining, boolean idle, double x, double y, double h) {
        double parkReserve = 0;
        if (match && config.parkEnabled() && phase != Phase.PARK) {
            // A robot that shot from near the spot parks from where it is (v53), not via the spot.
            double nearSpot =
                    match
                                    && (phase == Phase.SETTLE
                                            || phase == Phase.ALIGN_SHOT
                                            || phase == Phase.SECOND
                                            || phase == Phase.PARK_WAIT)
                            ? MUST_SHOOT_ALIGN_IN
                            : 1.5;
            PollenHiveRoute.Node[] approach = parkApproach(nearSpot, x, y, h);
            parkReserve = collectionParkReserve;
            if (idle) parkReserve += config.activeParkAt() - config.idleParkAt();
            if (approach != null)
                parkReserve += PollenHiveRoute.parkApproachSeconds(approach, x, y, h);
            // v82: a drive that stops short of points needs longer for every leg. Leave earlier.
            if (weakDrive)
                parkReserve +=
                        WEAK_DRIVE_S_PER_LEG
                                * ((approach == null ? 0 : approach.length)
                                        + config.collectionPark().length);
            else if (!firstShotDone) { // v82: never reached the spot: the park drive starts from
                // here instead
                PollenHiveRoute.Node[] direct = config.collectionPark();
                parkReserve +=
                        Math.max(
                                0,
                                PollenHiveRoute.planned(direct, x, y)
                                        - PollenHiveRoute.planned(direct, shotX, shotY));
            }
            if (remaining <= parkReserve) {
                startPark(
                        now,
                        String.format(
                                Locale.US,
                                "Park deadline during %s, %.2f s left, %s by %.1f",
                                phase,
                                remaining,
                                idle ? "idle" : "working",
                                idle ? config.idleParkAt() : config.activeParkAt()),
                        approach,
                        x,
                        y,
                        h);
            }
        }

        return parkReserve;
    }

    private boolean checkCell(
            IsHiveReadyForShot.Frame frame, double now, boolean settled, boolean volleyStarted) {
        boolean checksHive = checksHive();
        // As on the v73 robot, only count UP once settled for the gated volley.
        if (checksHive && settled) hive.updateForAutonomous(frame, now);
        else hive.reset();
        boolean hiveReady = checksHive && hive.isHiveReadyForShot(now);
        if (checksHive) {
            if (!hiveReady) {
                hiveUpSince = Double.NaN;
                if (!volleyStarted) hiveUpLatched = false;
            } else if (Double.isNaN(hiveUpSince)) hiveUpSince = now;
            if (now - hiveUpSince > HIVE_UP_BEFORE_VOLLEY_S) hiveUpLatched = true;
        }

        return hiveReady;
    }

    /** Losing the arm should cost at most the pickup. Keep the drive available for park. */
    void lostDrainer(double now, double x, double y, double h) {
        drainerFailed = true;
        if (phase == Phase.OUTBOUND || phase == Phase.FLOWER)
            parkNow(now, "Drainer unavailable during pickup", x, y, h);
    }

    private void finishVolley(double now, double remaining) {
        // A finished volley may leave balls behind: keep clearing while the robot moves on.
        if (feedSeconds > 0) startClearOut(now);
        if (phase == Phase.FIRST && feedSeconds > 0) {
            if (drainerFailed) waitForPark(now, "Drainer unavailable");
            else if (config.flowerDrainOff())
                waitForPark(
                        now,
                        "First feed duration complete; flower drain off (forward-back cycles 0)");
            else if (!preloadFeedSeen)
                waitForPark(now, "No preload feed with launcher turning; keep intake off");
            else if (config.parkEnabled() && remaining < collectionParkReserve + pickupTripSeconds)
                waitForPark(now, "Too late for pickup and park; clear preloads here");
            else outbound(now, "First feed duration complete");
        } else waitForPark(now, "Shot complete");
    }

    /** Return true when we can start the trip home on this very tick. */
    private boolean collect(Output o, double now, double x, double y, double h, double velocity) {
        PollenCollectionSequence.Output c = collection.tick(now, x, y, h, true);
        motionPhase = c.phase;
        if (c.note != null) decision += " " + c.note;
        if (c.contactLimit != null) decision += " CONTACT LIMIT: " + c.contactLimit;
        if (!c.done && c.fault == null) {
            o.forward = c.forward;
            o.strafe = c.strafe;
            o.turn = c.turn;
            o.intake = c.intake;
            o.drainerDown = c.drainerDown;
            // v73: as in TeleOp, pull balls on from the intake. With the agitator off they
            // piled up there and locked the intake (2026-12-11).
            if (c.intake > 0 && velocity < FLYWHEEL_SLOW_TPS)
                o.agitator = PollenConfig.AGITATOR_INTAKE_POWER;
            return false;
        }
        PollenHiveRoute.Node[] home = homeLegs(x, y, h);
        if (home == null) {
            parkNow(now, "No room to turn back to the shot spot", x, y, h);
            return false;
        }
        returnToShot(now, home, c.done ? "Collection complete" : c.fault);
        if (c.done) intakeUntil = now + config.collectionSettings().get("hold");
        return c.fault == null;
    }

    private void applyMechanisms(Output o, double now, double velocity) {
        if (match
                && (phase == Phase.TO_SHOT
                        || phase == Phase.RETURN
                        || phase == Phase.SETTLE
                        || phase == Phase.ALIGN_SHOT
                        || phase == Phase.SECOND)) o.launcher = config.launcherSpeed();
        if (phase != Phase.DONE) {
            applyClearOut(o, now);
            // Four preloads or a full TeleOp load may be aboard. Avoid picking up a fifth on
            // a drive, turn or park. Preserve stationary feed assist and the collection command.
            if (match) {
                if (o.feed && o.agitator > 0 && velocity > 0) o.intake = 1;
                if (phase == Phase.RETURN && now < intakeUntil) o.intake = 1;
                if (phase == Phase.PARK && config.parkIntake()) {
                    o.intake = PollenConfig.PARK_INTAKE_POWER;
                    // As when collecting: never push balls into a flywheel that is still turning.
                    if (velocity < FLYWHEEL_SLOW_TPS) o.agitator = PollenConfig.PARK_AGITATOR_POWER;
                }
            } else if (o.feed) {
                o.intake = 1;
            }
        }
        if (o.launcher > 0) {
            // A single zero tick between phases is not a new spin-up.
            if (Double.isNaN(launcherOnAt) || now - launcherLastOn > MAX_LOOP_GAP_S)
                launcherOnAt = now;
            launcherLastOn = now;
        }
        // v72: the flower modes turn around close to the flower, so the drainer stays fully up on
        // the way
        // there and only comes down once the robot is at the flower lineup spot.
        o.drainerShoot = o.launcher > 0 && phase != Phase.FLOWER && phase != Phase.OUTBOUND;
    }

    /**
     * Clear-out: after a match volley, the agitator keeps delivering and the launcher keeps
     * shooting for the same set seconds, so the robot is empty before it collects again. Both stop
     * on the same tick, so the agitator never pushes a ball into a stopped launcher. Only the
     * agitator and launcher are set here. Clear-out does not run the pickup roller.
     */
    private void startClearOut(double now) {
        clearOutUntil = now + config.clearOutSeconds();
    }

    private void endClearOut() {
        clearOutUntil = Double.NEGATIVE_INFINITY;
    }

    private void applyClearOut(Output o, double now) {
        if (now >= clearOutUntil) return;
        o.agitator = Math.max(o.agitator, config.values.get("feedAgitator"));
        o.launcher = Math.max(o.launcher, config.launcherSpeed());
        decision += String.format(Locale.US, " clear_out_s_left=%.2f", clearOutUntil - now);
    }

    private void alignForReturnShot(double now, double headingError) {
        alignUntil =
                now
                        + PollenOdometryDrive.turnTimeoutSeconds(
                                Math.abs(headingError), config.turnPower());
        reason =
                String.format(
                        Locale.US, "Correcting heading to %.1f degrees", Math.toDegrees(shotH));
        enter(Phase.ALIGN_SHOT, now);
    }

    private void outbound(double now, String why) {
        firstShotDone = true;
        reason = why + "; starting collection trip";
        motion = new PollenHiveMotion(config.collectionOutbound());
        enter(Phase.OUTBOUND, now);
    }

    private void returnToShot(double now, PollenHiveRoute.Node[] home, String why) {
        reason = why + "; returning to shooting position";
        collection = null;
        motion = new PollenHiveMotion(home);
        enter(Phase.RETURN, now);
    }

    private void enter(Phase p, double now) {
        phase = p;
        if (p == Phase.TO_SHOT || p == Phase.RETURN)
            aimGivenUp = reaimed = false; // a new approach gets its own aim turn
        if (p == Phase.TO_SHOT || p == Phase.OUTBOUND || p == Phase.RETURN) legRetries = 0;
        if (p == Phase.TO_SHOT || p == Phase.OUTBOUND || p == Phase.PARK) departed = true;
        motionPhase = "";
        phaseAt = now;
        feedSeconds = 0;
        wasFeeding = false;
        hiveUpSince = Double.NaN;
        hiveUpLatched = false;
    }

    private void waitForPark(double now, String why) {
        if (!config.parkEnabled()) {
            stop(why);
            return;
        }
        reason = why + "; waiting for park deadline";
        enter(Phase.PARK_WAIT, now);
    }

    /** Legs back to the shot spot, or null when there is no room to turn around on the way. */
    private PollenHiveRoute.Node[] homeLegs(double x, double y, double h) {
        try {
            return config.collectionReturn(x, y, h);
        } catch (IllegalArgumentException noRoom) {
            return null;
        }
    }

    /**
     * A stalled loop or a missing position: the current leg and collection step go on afterwards.
     */
    private void skipTime(double seconds) {
        if (motion != null) motion.skip(seconds);
        if (collection != null) collection.skip(seconds);
    }

    /**
     * v62 match rule: a leg that fails (blocked, timed out) never ends the auto. Try it once more,
     * then give up the trip and park. A failed PARK leg waits a moment and tries again, gentler,
     * until time runs out; a park turn that fails twice is skipped and the robot parks crooked.
     */
    private void motionFailed(double now, String fault, double x, double y, double h) {
        PollenHiveRoute.Node[] left = motion.remaining();
        boolean toSpot = left.length > 0 && !left[0].turn && atSpot(left[0]);
        if (phase != Phase.PARK) {
            if (legRetries++ < 1) {
                reason = fault + "; trying this leg again";
                motion = new PollenHiveMotion(left);
            } else {
                spotBlocked |= toSpot;
                parkNow(now, fault + " twice; parking", x, y, h);
            }
            return;
        }
        // v82: something is in the way of a waypoint. Parking does not need it: go on to the next
        // one.
        boolean second = ++parkRetries >= 2;
        if (left.length > 1 && !left[0].turn) {
            PollenHiveRoute.Node[] next = Arrays.copyOfRange(left, 1, left.length);
            if (toSpot || (second && config.pathClear(next, x, y))) {
                spotBlocked |= toSpot;
                left = next;
            }
        }
        if (second && left.length > 0 && !left[0].turn) left = sidestep(left, x, y, h);
        if (second && left.length > 0 && left[0].turn) left = PollenHiveRoute.atHeading(left, h);
        motion = new PollenHiveMotion(PollenHiveRoute.limitPower(left, PARK_RETRY_POWER)).parking();
        parkRetryAt = now + PARK_RETRY_WAIT_S;
        reason = fault + " while parking; retry " + parkRetries;
    }

    /**
     * v81: see LEAVE_TURN_S. Only the next leg keeps the current heading; the ones after it
     * straighten up.
     */
    private boolean turnIsStuck(
            double now, PollenHiveMotion.Output m, double x, double y, double h) {
        PollenHiveRoute.Node[] left = motion.remaining();
        double off = Math.abs(Math.toDegrees(PollenOdometryDrive.wrap(h - left[0].h)));
        if (off > LEAVE_TURN_MAX_DEG) {
            if (m.turnStuckSeconds < RETRY_TURN_S) return false;
            motionFailed(now, m.phase + " blocked", x, y, h);
            return true;
        }
        leftTurn = true;
        reason =
                String.format(
                        Locale.US,
                        "%s blocked %.1f deg short; driving off at this heading",
                        m.phase,
                        off);
        motion = new PollenHiveMotion(keepHeading(Arrays.copyOfRange(left, 1, left.length), h));
        if (phase == Phase.PARK) motion.parking();
        return true;
    }

    private static PollenHiveRoute.Node[] keepHeading(PollenHiveRoute.Node[] legs, double h) {
        if (legs.length == 0 || legs[0].turn) return legs;
        PollenHiveRoute.Node[] out = legs.clone();
        out[0] = PollenHiveRoute.atHeading(new PollenHiveRoute.Node[] {legs[0]}, h)[0];
        return out;
    }

    /** Park now from wherever the robot is. Also used by the OpMode after repeated errors. */
    void parkNow(double now, String why, double x, double y, double h) {
        if (!match || phase == Phase.DONE || phase == Phase.PARK) return;
        if (!config.parkEnabled()) {
            stop(why);
            return;
        }
        startPark(now, why, parkApproach(MUST_SHOOT_ALIGN_IN, x, y, h), x, y, h);
    }

    static final double SIDESTEP_IN = 10, WEAK_DRIVE_S_PER_LEG = .5;

    /**
     * v82: still blocked, so go around: first move to one side, then try the other side, then each
     * side with a step back. Each retry starts with the next choice; only clear paths are driven.
     */
    private PollenHiveRoute.Node[] sidestep(
            PollenHiveRoute.Node[] legs, double x, double y, double h) {
        PollenHiveRoute.Node n = legs[0];
        double d = Math.hypot(n.x - x, n.y - y);
        if (d < PollenHiveMotion.NEARLY_THERE_IN) return legs;
        for (int i = 0; i < 4; i++) {
            int choice = (parkRetries + i) % 4;
            double back = choice < 2 ? SIDESTEP_IN / d : 0,
                    side = (choice % 2 == 0 ? 1 : -1) * SIDESTEP_IN / d;
            PollenHiveRoute.Node[] out = new PollenHiveRoute.Node[legs.length + 1];
            System.arraycopy(legs, 0, out, 1, legs.length);
            out[0] =
                    new PollenHiveRoute.Node(
                            "SIDESTEP",
                            x - (n.y - y) * side - (n.x - x) * back,
                            y + (n.x - x) * side - (n.y - y) * back,
                            Math.toDegrees(h),
                            n.power,
                            false,
                            false,
                            0);
            if (config.pathClear(out, x, y)) return out;
        }
        return legs;
    }

    private boolean atSpot(PollenHiveRoute.Node n) {
        return Math.hypot(n.x - shotX, n.y - shotY) < .1;
    }

    /**
     * Legs to drive before the park route, which starts at the shot spot; null = park straight from
     * here. v82: missing the spot never costs the park, so a spot that cannot be reached is left
     * out.
     */
    private PollenHiveRoute.Node[] parkApproach(double nearSpot, double x, double y, double h) {
        if (!firstShotDone || Math.hypot(x - shotX, y - shotY) <= nearSpot) return null;
        PollenHiveRoute.Node[] left =
                motion == null ? new PollenHiveRoute.Node[0] : motion.remaining();
        // Already returning: finish the legs left, never rebuild the return from the collection
        // site.
        if (phase == Phase.OUTBOUND && left.length > 0 && atSpot(left[0]))
            return null; // it never left for the collection
        PollenHiveRoute.Node[] legs =
                phase == Phase.RETURN && motion != null ? left : homeLegs(x, y, h);
        if (legs != null && spotBlocked && legs.length > 0 && atSpot(legs[legs.length - 1]))
            legs = Arrays.copyOf(legs, legs.length - 1);
        return legs == null || legs.length == 0 ? null : legs;
    }

    private void startPark(
            double now, String why, PollenHiveRoute.Node[] approach, double x, double y, double h) {
        PollenHiveRoute.Node[] route = config.collectionPark();
        if (approach != null) {
            PollenHiveRoute.Node[] combined =
                    Arrays.copyOf(approach, approach.length + route.length);
            System.arraycopy(route, 0, combined, approach.length, route.length);
            route = combined;
        }
        // Interrupted part way through a turnaround: face the hive again where there is room.
        boolean turns = false;
        for (PollenHiveRoute.Node n : route) turns |= n.turn;
        // v81: a ball just stopped this turn. Get away from it first; do not try the same turn
        // again.
        if (leftTurn
                && !turns
                && approach != null
                && Math.abs(PollenOdometryDrive.wrap(h)) <= Math.toRadians(LEAVE_TURN_MAX_DEG))
            route = keepHeading(route, h);
        else if (!turns
                && Math.abs(PollenOdometryDrive.wrap(h)) > Math.toRadians(TURN_BEFORE_PARK_DEG))
            route = config.turnFirst(route, x, y, h);
        collection = null;
        endClearOut(); // the park deadline wins over clearing
        reason = why;
        motion = new PollenHiveMotion(route).parking();
        enter(Phase.PARK, now);
    }
}
