package bob;

import java.util.*;
import org.firstinspires.ftc.teamcode.pollen.PollenFacing;
import org.firstinspires.ftc.teamcode.pollen.PollenHiveAnchor;
import static java.lang.Math.*;
import static bob.Setup.*;
import static bob.Input.*;
import static bob.Vision.*;

/**
 * One solo run: the field, the balls and one robot. Start reading at step(). A run is a two-minute
 * drill, the last 30 seconds of a match, or 30 seconds of AUTO followed by TeleOp (Setup.start).
 *
 * Field inches, +x right and +y down (toward the audience). Heading is clockwise degrees from up.
 * Profile R is PollenBot (PollenPractice makes its decisions). A-D are lab experiments (Brain).
 */
final class World {
    // Practice assumptions. See docs/HANDOFF.md for measurement status.
    /** G407: a robot may not control more than four scoring elements. */
    static final int MAX_LOAD = 4;
    /** Pollen that tips the opening cell (three nectar are staged in it), then an empty one. Field
     * staff calibrate each hive to these counts. Launched balls can differ. */
    static final int FIRST_TIP_BALLS = 3, NEXT_TIP_BALLS = 8;
    /** Points from the Competition Manual, table 10-2. */
    static final int TIP_POINTS = 20, IN_CELL_POINTS = 2, LEAVE_POINTS = 3, PARK_POINTS = 5;
    static final int STAGED_NECTAR = 3, FLOWER_POLLEN = 4;
    /** Bob shakes flower pollen loose by swinging sideways at least this fast with the drainer in. */
    static final double SHAKE_IN_S = 3, FLOWER_DRAG = .5, FLOWER_HALF_WIDTH_IN = 3.5, FLOWER_REACH_IN = 16.5;
    static final int TIP_TICKS = 65, PICKUP_RETRY_TICKS = 14, FULL_RETRY_TICKS = 18;
    static final double INTAKE_MIN_IN = 5, INTAKE_MAX_IN = 11, INTAKE_HALF_WIDTH_IN = 8;
    static final double ELEVATION_SD_DEG = .85, YAW_SD_DEG = 1.7, SPEED_SD_FRACTION = .023;
    /** Odometry error per inch driven and per root second, at drift scale 1. */
    static final double DRIFT_FORWARD = .003, DRIFT_SIDEWAYS = .004, DRIFT_HEADING_DEG = .08;
    /** Lab launcher only: speed change limit, and what one ball costs it. */
    static final double LAB_SPIN_IN_S2 = 360, LAB_SPEED_KEPT = .86, HOOD_DEG_S = 42;
    static final int LAB_COOLDOWN_TICKS = 11;

    record Floor(double x, double y) {}

    /** A ball in the air. Position, velocity and height are at the moment of release. */
    record Ball(double x, double y, double vx, double vy, double vz, int start, int end, int face,
                int id, double heading, boolean auto, double releaseHeight, int feedStart,
                double chassisX, double chassisY) {
        // If the opening is beyond reach, show the flight up to its apex.
        double flightSeconds() { return Shot.flightSeconds(vz, releaseHeight); }
        double arrivalTick() { return start + flightSeconds() * HZ; }
        double z(double dt) { return releaseHeight + vz * dt - GRAVITY * .5 * dt * dt; }
    }

    record Arrival(Ball ball, Shot.Result result) {}

    // The run: settings, controllers, and everything needed to replay or explain it.
    final Setup cfg;
    final Brain brain;
    final PollenPractice robot; // null in the lab profiles
    final AutoPractice auto; // null unless the run starts with AUTO
    final Vision camera;
    final Random shotRandom, intakeRandom, driftRandom;
    final List<Input> log = new ArrayList<>();
    final List<String> events = new ArrayList<>();
    final Map<String, Integer> waits = new TreeMap<>();
    int tick;
    String event = "Ready for practice";

    // What happened during the latest tick only.
    final List<String> notices = new ArrayList<>();
    final List<Arrival> arrivals = new ArrayList<>();
    Ball departure;

    // The hive. face is the raised cell: +1 audience side, -1 scoring side.
    int face, tipping, tipDuration, inside, need = FIRST_TIP_BALLS, tips, partnerTips;
    int nectar; // staged in the opening cell of a match

    // Pollen and score. blocked counts balls met with four aboard.
    final List<Floor> floor = new ArrayList<>();
    final List<Ball> air = new ArrayList<>();
    final int[] flowers = {FLOWER_POLLEN, FLOWER_POLLEN, FLOWER_POLLEN, FLOWER_POLLEN};
    int autoPoints;
    private Floor fifth;
    int load = MAX_LOAD, picked, released, made, missed, blocked;

    // Where the robot really is, and what its odometry believes.
    double x, y, h, vx, vy, omega, distance;
    double driftX, driftY, headingError;
    Pose odo;

    // Mechanisms. pending and cooldown count ticks to the next release.
    Brain.Command command;
    double[] wheels = {0, 0, 0, 0};
    double yaw, hood = FIXED_HOOD_DEG, speed;
    int feedStart, pending, cooldown, intakeTimer;
    boolean automatic, jammed, blind, intake;

    // Practice statistics.
    int firstReady = -1, fullTicks, readyTicks;

    World(Setup c) {
        cfg = c;
        robot = c.robot() ? new PollenPractice(c) : null;
        auto = c.match() ? new AutoPractice(c) : null;
        brain = new Brain(c);
        camera = new Vision(c);
        // Separate generators, so changing one kind of luck leaves the others alone.
        driftRandom = new Random(c.seed() + 117L);
        shotRandom = new Random(c.seed() + 13L);
        intakeRandom = new Random(c.seed() + 97L);
        x = cfg.startX();
        y = cfg.startY();
        h = cfg.startHeading();
        face = cfg.side();
        if (cfg.match()) stageMatch();
        else scatterPollen();
        if (cfg.endgame()) stageEndgame();
        odo = pose(true);
        command = robot != null ? robot.step(this, Input.IDLE, null)
                : brain.step(0, Input.IDLE, odo, null, new Brain.Feedback(0, FIXED_HOOD_DEG, 0, MAX_LOAD, false, 0));
    }

    /** Loose-pollen practice layout, intentionally not a competition starting field. */
    private void scatterPollen() {
        for (int end : new int[]{-1, 1}) {
            for (int j = 0; j < 4; j++) {
                floor.add(new Floor((j * 6 + 31) * cfg.side(), end * 46));
                floor.add(new Floor(-(j * 6 + 31) * cfg.side(), end * 36));
            }
            floor.add(new Floor(3 * cfg.side(), end * 43));
            floor.add(new Floor(13 * cfg.side(), end * 31));
        }
    }

    /** The real start: four pollen in each garden and flower, three nectar in our UP cell. */
    private void stageMatch() {
        for (int side : new int[]{-1, 1})
            for (double x : Field.GARDEN_POLLEN_X) floor.add(new Floor(side * x, side * Field.GARDEN_POLLEN_Y));
        nectar = STAGED_NECTAR;
        event = cfg.start() == PRIMARY ? "Primary AUTO" : "Secondary AUTO";
    }

    /** Four aboard, a known count in our cell, and Bob anywhere on the field. The coach decides. */
    private void stageEndgame() {
        var spot = new Random(cfg.seed() + 311L);
        face = spot.nextBoolean() ? 1 : -1;
        need = NEXT_TIP_BALLS;
        inside = cfg.start();
        do {
            x = (2 * spot.nextDouble() - 1) * Field.START_Y;
            y = (2 * spot.nextDouble() - 1) * Field.START_Y;
            h = 360 * spot.nextDouble() - 180;
        } while (!Field.clear(x, y, h));
        event = "Thirty. " + inside + " in. " + (need - inside) + " to tip";
    }

    boolean inAuto() { return auto != null && tick < AUTO_TICKS; }

    /** Alliance points if the run ended now. The partner's own LEAVE and PARK are not simulated. */
    int points() {
        int waiting = tipping > 0 ? 0 : inside + nectar;
        return autoPoints + TIP_POINTS * tips + IN_CELL_POINTS * waiting + (parked() ? PARK_POINTS : 0);
    }

    boolean parked() { return Field.parked(x, y, h, cfg.side()); }

    /** LEAVE needs the robot off the wall when AUTO ends. PARK needs part of it in our zone. */
    private void endAuto() {
        boolean left = max(abs(x), abs(y)) + Drive.extent(h) < Field.WALL_IN - .1;
        autoPoints = (left ? LEAVE_POINTS : 0) + (parked() ? PARK_POINTS : 0);
        robot.runAuto(new org.firstinspires.ftc.teamcode.pollen.PollenHiveAuto.Output());
        announce("AUTO over · " + (left ? "left" : "no leave") + " · " + (parked() ? "parked" : "not parked")
                + " · " + load + " aboard");
    }

    Pose pose(boolean valid) { return new Pose(x, y, h, vx, vy, omega, valid); }

    void announce(String message) {
        event = message;
        notices.add(message);
        events.add(tick + " " + message);
    }

    /** One 20 ms pass: the hive, the sensors, a decision, then motion and balls. */
    void step(Input u) {
        if (tick >= cfg.limit()) return;
        notices.clear();
        departure = null;
        arrivals.clear();
        log.add(u);

        moveHive(u);
        readFaults(u);
        Exposure frame = readSensors(u);
        Input driver = inAuto() ? auto.step(this, u, frame) : u;
        command = decide(driver, frame);
        countWaiting(u);

        if (robot != null) robot.feed(this);
        else labFeed(u);
        drive(driver);
        if (pending > 0 && --pending == 0) launch();
        collect(u);

        tick++;
        settle();
        if (auto != null && tick == AUTO_TICKS) endAuto();
        if (tick == cfg.limit() && cfg.start() != DRILL) announce("Final · " + points() + " points");
    }

    private void moveHive(Input u) {
        if (tipping > 0 && --tipping == 0) flip();
        // In a match the partner opens once. In the drill it tips again and again.
        int every = cfg.partner() * HZ;
        boolean partnerTurn = every > 0 && tick > 0 && (cfg.match() ? tick == every : tick % every == 0);
        if (u.held(TIP) || partnerTurn) tip(true);
    }

    void tip(boolean partner) {
        if (tipping > 0) return;
        tipping = tipDuration = TIP_TICKS;
        tips++;
        if (partner) {
            partnerTips++;
            // The partner's own balls did it, and they spill onto the field like ours.
            if (cfg.match()) inside = need;
        }
        announce(partner ? "Partner tipped hive" : "Hive tipped");
    }

    /** The tip is over: the balls spill out and the other cell is up. */
    void flip() {
        for (int i = 0; i < inside; i++) {
            double a = 2 * PI * i / max(1, inside);
            floor.add(new Floor(cfg.hiveX() + 14 * cos(a), face * (34 + 10 * sin(a))));
        }
        inside = nectar = 0;
        need = NEXT_TIP_BALLS;
        face = -face;
        announce("Cell up · " + (face == 1 ? "audience" : "scoring"));
    }

    private void readFaults(Input u) {
        if (u.held(JAM)) {
            jammed = true;
            announce("Feeder jam");
        }
        if (robot == null && u.held(REVERSE) && jammed) {
            jammed = false;
            announce("Jam cleared");
        }
        blind = u.held(BLIND);
    }

    /** The robot sees only a delayed camera frame and drifting odometry, never the truth. */
    private Exposure readSensors(Input u) {
        odo = new Pose(x + driftX, y + driftY, wrap(h + headingError), vx, vy, omega, !u.held(ODO));
        return camera.sample(tick, pose(true), odo, yaw, tipping > 0 ? 0 : face, u);
    }

    private Brain.Command decide(Input u, Exposure frame) {
        if (robot != null) {
            brain.track.update(tick, frame);
            return inAuto() ? robot.autoReport(this, u) : robot.step(this, u, frame);
        }
        boolean busy = pending > 0 || cooldown > 0 || jammed;
        return brain.step(tick, u, odo, frame, new Brain.Feedback(yaw, hood, speed, load, busy, pending));
    }

    private void countWaiting(Input u) {
        if (!jammed && (command.why().equals("Ready") || command.why().equals("Auto release"))) {
            if (firstReady < 0) firstReady = tick;
            readyTicks++;
        } else if (load > 0 && u.held(AUTO)) waits.merge(command.why(), 1, Integer::sum);
        if (load == MAX_LOAD) fullTicks++;
    }

    private void labFeed(Input u) {
        if (cooldown > 0) cooldown--;
        if (pending > 0 && (jammed || !odo.valid() || u.held(REVERSE)
                || automatic && (!u.held(AUTO) || abs(u.turn()) >= .12
                        || !brain.track.locked || !brain.track.state.equals("UP")))) {
            pending = 0;
            announce("Feed cancelled");
        } else if (pending == 0 && command.feed()) {
            feedStart = tick;
            pending = cfg.feedTicks();
            automatic = !u.held(FIRE);
            announce(automatic ? "Auto feed" : "Manual feed");
        }
    }

    private void drive(Input u) {
        wheels = PollenFacing.mix(u.forward(), u.right(), command.turn());
        if (robot != null) for (int i = 0; i < 4; i++) wheels[i] *= robot.tuning.driveScale();
        // Lab controllers stop without a position. PollenBot's driver keeps the sticks.
        if (robot == null && !odo.valid()) Arrays.fill(wheels, 0);
        // The flower rubs on the drainer. Estimated from how long recorded swings took.
        if (flowerAtDrainer() >= 0) for (int i = 0; i < 4; i++) wheels[i] *= FLOWER_DRAG;
        double oldX = x, oldY = y;
        for (int i = 0; i < 4; i++) moveParts(DT / 4);
        driftOdometry(x - oldX, y - oldY);
    }

    private void moveParts(double dt) {
        Drive.integrate(this, dt, cfg.volts(), true);
        boolean fullTurn = cfg.range() == 360;
        double goal = fullTurn ? yaw + wrap(command.yaw() - yaw) : command.yaw();
        yaw = approach(yaw, goal, cfg.slew() * dt);
        if (fullTurn) yaw = wrap(yaw);
        hood = approach(hood, command.hood(), HOOD_DEG_S * dt);
        if (robot == null) speed = approach(speed, command.speed(), LAB_SPIN_IN_S2 * dt);
        else {
            robot.spin(tick * DT, dt);
            speed = robot.exitSpeed(robot.measuredTps);
        }
    }

    /** Encoder scale error in the robot's own directions, plus a seeded gyro random walk. */
    private void driftOdometry(double dx, double dy) {
        double forward = dx * sn(h) - dy * cs(h);
        double right = dx * cs(h) + dy * sn(h);
        driftX += cfg.drift() * (DRIFT_FORWARD * forward * sn(h) - DRIFT_SIDEWAYS * right * cs(h));
        driftY -= cfg.drift() * (DRIFT_FORWARD * forward * cs(h) + DRIFT_SIDEWAYS * right * sn(h));
        headingError += cfg.drift() * DRIFT_HEADING_DEG * sqrt(DT) * driftRandom.nextGaussian();
    }

    private void collect(Input u) {
        if (intakeTimer > 0) intakeTimer--;
        double power = robot != null ? robot.roller : u.held(IN) && !u.held(REVERSE) ? 1 : 0;
        intake = power > 0 && load < MAX_LOAD;
        if (intakeTimer > 0 || power <= 0) return;
        drainFlower(power);
        for (int i = 0; i < floor.size(); i++) {
            if (!atIntake(floor.get(i))) continue;
            if (load >= MAX_LOAD) {
                // Bob has no ball counter. On the field this ball could come in and break G407.
                if (fifth != floor.get(i)) fifthBall();
                fifth = floor.get(i);
                intakeTimer = FULL_RETRY_TICKS;
            } else if (pickUp(power, "Collected pollen")) floor.remove(i);
            return;
        }
    }

    private boolean pickUp(double power, String message) {
        boolean caught = intakeRandom.nextDouble() * 100 < cfg.pickup() * power;
        if (caught) {
            load++;
            picked++;
        }
        announce(caught ? message : "Pickup slipped");
        intakeTimer = PICKUP_RETRY_TICKS;
        return caught;
    }

    private void fifthBall() {
        blocked++;
        announce("Fifth ball at the intake");
    }

    /** With the drainer under a flower, sideways swings shake its pollen loose one ball at a time. */
    private void drainFlower(double power) {
        double sideways = vx * cs(h) + vy * sn(h);
        int i = flowerAtDrainer();
        if (i < 0 || flowers[i] == 0 || abs(sideways) < SHAKE_IN_S) return;
        if (load >= MAX_LOAD) {
            fifthBall();
            flowers[i]--; // it falls out whether or not there is room for it
            intakeTimer = FULL_RETRY_TICKS;
        } else if (pickUp(power, "Flower pollen")) flowers[i]--;
    }

    /** Which flower the lowered drainer is in, or -1. */
    private int flowerAtDrainer() {
        if (robot == null || !robot.down) return -1;
        for (int i = 0; i < flowers.length; i++) {
            double dx = Field.FLOWERS[i][0] - x, dy = Field.FLOWERS[i][1] - y;
            double ahead = dx * sn(h) - dy * cs(h), right = dx * cs(h) + dy * sn(h);
            if (ahead > 0 && ahead < FLOWER_REACH_IN && abs(right) < FLOWER_HALF_WIDTH_IN) return i;
        }
        return -1;
    }

    private boolean atIntake(Floor p) {
        double dx = p.x - x, dy = p.y - y;
        double ahead = dx * sn(h) - dy * cs(h), right = dx * cs(h) + dy * sn(h);
        return ahead >= INTAKE_MIN_IN && ahead <= INTAKE_MAX_IN && abs(right) <= INTAKE_HALF_WIDTH_IN;
    }

    /** Where the ball leaves the robot. PollenBot's launcher is off center, the lab's is centered. */
    private double[] outlet() {
        if (robot == null) return new double[]{x, y};
        double[] route = PollenHiveAnchor.launcher(-y, -x, -toRadians(h));
        return new double[]{-route[1], -route[0]};
    }

    private void launch() {
        if (load <= 0) throw new IllegalStateException("No ball");
        double scatter = cfg.scatter() * .01;
        double elevation = hood + shotRandom.nextGaussian() * scatter * ELEVATION_SD_DEG;
        double direction = h + yaw + shotRandom.nextGaussian() * scatter * YAW_SD_DEG;
        double exit = speed * (1 + shotRandom.nextGaussian() * scatter * SPEED_SD_FRACTION);
        double up = exit * sn(elevation), along = exit * cs(elevation);
        // Physics for this tick has finished. The next frame is time zero for the ball.
        int start = tick + 1;
        int end = start + max(1, (int) ceil(Shot.flightSeconds(up, cfg.releaseHeight()) * HZ));
        double[] outlet = outlet();
        departure = new Ball(outlet[0], outlet[1],
                vx + along * sn(direction), vy - along * cs(direction), up,
                start, end, face, released + 1, h, automatic, cfg.releaseHeight(), feedStart, x, y);
        air.add(departure);
        air.sort(Comparator.comparingDouble(Ball::arrivalTick));
        released++;
        load--;
        if (robot == null) {
            cooldown = LAB_COOLDOWN_TICKS;
            speed *= LAB_SPEED_KEPT;
        } else {
            cooldown = round(cfg.spacingMs() * HZ / 1000f);
            robot.measuredTps -= PollenPractice.DIP_TPS;
        }
        announce("Released #" + released);
    }

    /** Judge every ball that has come down, in order of its exact arrival time. */
    void settle() {
        for (var it = air.iterator(); it.hasNext();) {
            Ball b = it.next();
            if (tick < b.end) continue;
            it.remove();
            Shot.Result result = Shot.judge(b, cfg.hiveX(), face, tipping > 0);
            arrivals.add(new Arrival(b, result));
            if (result.hit()) {
                made++;
                inside++;
                announce("Scored pollen");
                if (inside >= need) tip(false);
            } else {
                missed++;
                announce("Missed cell");
                double t = b.flightSeconds(), landX = b.x + b.vx * t, landY = b.y + b.vy * t + b.face * 16;
                floor.add(new Floor(clamp(landX, -60, 60), clamp(landY, -60, 60)));
            }
        }
    }

    String why() { return inAuto() ? auto.phase : jammed ? "Jam · reverse" : pending > 0 ? "Feeding" : command.why(); }
}
