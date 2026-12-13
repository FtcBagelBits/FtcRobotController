package org.firstinspires.ftc.teamcode.pollen;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * Both matches use one angled shot spot, one flower trip and a park. Coordinates start at the robot
 * center. X points toward the hive, Y to the left. Settings carry units. Motion nodes use inches
 * and radians.
 */
public final class PollenHiveRoute {
    public enum Plan {
        PRIMARY("primary-side-flower", PollenCollectionSequence.Kind.SIDE_FLOWER),
        SECONDARY("secondary-angled", PollenCollectionSequence.Kind.FLOWER);

        final String profile;
        final PollenCollectionSequence.Kind flower;

        Plan(String profile, PollenCollectionSequence.Kind flower) {
            this.profile = profile;
            this.flower = flower;
        }
    }

    public final Plan plan;
    public final boolean secondary;
    public final PollenHiveSettings.Values values;
    private static final double PARK_SETTLE_PER_LEG = .4;
    private static final String COLLECTION_PREFIX = "collection.";

    /**
     * Side flower: robot center this far from the side wall when the drainer comes down, the same
     * distance the secondary uses from its wall (9 in + 41.58 cm).
     */
    private static final double SIDE_FLOWER_STANDOFF_CM =
            PollenFieldGeometry.ROBOT_HALF_INCHES * PollenFieldGeometry.INCH_TO_CM + 41.58;

    /**
     * Entry rows for the side flower: cm forward of the start, and cm left of the hive's center.
     */
    static final double SIDE_FLOWER_FORWARD_CM =
            (PollenFieldGeometry.END_WALL_INCHES
                            - PollenFieldGeometry.ROBOT_HALF_INCHES
                            - PollenFieldGeometry.SIDE_FLOWER_Z_INCHES)
                    * PollenFieldGeometry.INCH_TO_CM;

    static final double SIDE_FLOWER_LEFT_CM =
            (PollenFieldGeometry.END_WALL_INCHES + PollenFieldGeometry.RED_HIVE_X_INCHES)
                            * PollenFieldGeometry.INCH_TO_CM
                    - SIDE_FLOWER_STANDOFF_CM;
    static final String SHOT_LEFT = "shotLeftIn",
            SHOT_AWAY = "shotAwayIn",
            AIM_LEFT = "aimTargetLeftIn";
    private static final PollenHiveSettings.Row[] ANGLED_ROWS = {
        new PollenHiveSettings.Row(
                SHOT_LEFT, "Angled shot spot left in (- = right)", 10.5, -10.5, .5, -24, 24),
        new PollenHiveSettings.Row(
                SHOT_AWAY, "Angled shot spot away from wall in", 8, 8, .5, 3, 24),
        new PollenHiveSettings.Row(
                AIM_LEFT,
                "Aim target in left of center",
                PollenConfig.AIM_TARGET_LEFT_IN,
                PollenConfig.AIM_TARGET_LEFT_IN,
                PollenConfig.AIM_TARGET_STEP_IN,
                -PollenConfig.AIM_TARGET_MAX_IN,
                PollenConfig.AIM_TARGET_MAX_IN)
    };
    static final String START_GAP = "startGapIn", PARK_INTAKE = "parkIntake";

    /**
     * v84, primary only: 1 = on the way to park run the intake backwards and the agitator gently
     * forwards.
     */
    private static final PollenHiveSettings.Row PARK_INTAKE_ROW =
            new PollenHiveSettings.Row(PARK_INTAKE, "Reverse intake while parking", 1, 1, 1, 0, 1);

    boolean parkIntake() {
        return !secondary && values.get(PARK_INTAKE) != 0;
    }

    private static final PollenHiveSettings.Row START_GAP_ROW =
            new PollenHiveSettings.Row(
                    START_GAP,
                    "Start gap to center seam in",
                    PollenFieldGeometry.PRIMARY_MIDLINE_GAP_INCHES,
                    PollenFieldGeometry.PRIMARY_MIDLINE_GAP_INCHES,
                    .25,
                    0,
                    8);

    /** Our cell's middle, cm LEFT of the start (0 for the secondary: its rows are its own). */
    double hiveLeftCm() {
        return secondary
                ? 0
                : PollenFieldGeometry.hiveLeftOfPrimaryStartInches(values.get(START_GAP))
                        * PollenFieldGeometry.INCH_TO_CM;
    }

    /** Launcher speed control for this run (INIT rows, v70). */
    double launcherP() {
        return values.get("launcherP");
    }

    double launcherF() {
        return values.get("launcherF");
    }

    /** Robot-center field X (red, inches) at the start. */
    double startXInches() {
        return secondary
                ? PollenFieldGeometry.SUPPORT_START_X_INCHES
                : PollenFieldGeometry.primaryStartXInches(values.get(START_GAP));
    }

    public PollenHiveRoute(Plan plan) {
        this.plan = plan;
        secondary = plan == Plan.SECONDARY;
        List<PollenHiveSettings.Row> rows =
                new ArrayList<>(Arrays.asList(PollenHiveSettings.ROUTE));
        if (secondary) {
            rows.add(
                    new PollenHiveSettings.Row(
                            "collectionEntryForward",
                            "End flower lineup forward cm",
                            41.58,
                            41.58,
                            1,
                            20.32,
                            75));
            rows.add(
                    new PollenHiveSettings.Row(
                            "collectionEntryLeft",
                            "End flower lineup left cm",
                            -34.06,
                            -34.06,
                            1,
                            -150,
                            0));
        } else {
            rows.add(START_GAP_ROW);
            rows.add(PARK_INTAKE_ROW);
            rows.add(
                    new PollenHiveSettings.Row(
                            "collectionEntryForward",
                            "Side flower lineup forward cm",
                            SIDE_FLOWER_FORWARD_CM,
                            SIDE_FLOWER_FORWARD_CM,
                            1,
                            75,
                            115));
            rows.add(
                    new PollenHiveSettings.Row(
                            "collectionEntryLeft",
                            "Side flower lineup left cm",
                            SIDE_FLOWER_LEFT_CM,
                            SIDE_FLOWER_LEFT_CM,
                            1,
                            60,
                            95));
        }
        rows.addAll(Arrays.asList(ANGLED_ROWS));
        rows.addAll(Arrays.asList(PollenHiveSettings.LAUNCHER_GAINS));
        for (PollenHiveSettings.Row row : PollenCollectionSequence.rows(plan.flower)) {
            // Matches already have their own cycle counts. Keep saved names for the other rows.
            if (row.key.equals("repeats") || row.key.equals("shakes")) continue;
            rows.add(
                    new PollenHiveSettings.Row(
                            COLLECTION_PREFIX + row.key,
                            row.label,
                            row.primary,
                            row.secondary,
                            row.step,
                            row.min,
                            row.max));
        }
        values =
                new PollenHiveSettings.Values(
                        rows.toArray(new PollenHiveSettings.Row[0]), secondary);
    }

    /** Camera rows follow these. Show only settings the selected mode uses. */
    public int[] menuOrder(PollenHiveAuto.Run run) {
        List<Integer> menu = new ArrayList<>();
        for (String key : new String[] {"side", "startDelay", "launcher", "launcherP", "launcherF"})
            menu.add(values.index(key));
        if (run == PollenHiveAuto.Run.SHOT_ONLY) {
            menu.add(values.index("firstFeed"));
            if (!secondary) menu.add(values.index("firstWindow"));
            menu.add(values.index("feedAgitator"));
            menu.add(values.index("feedPausePct"));
        } else {
            if (!secondary) menu.add(1, values.index(START_GAP));
            for (String key :
                    new String[] {
                        "matchTravelPower",
                        "matchFirstFeed",
                        "matchSecondFeed",
                        "matchFlowerShakes",
                        "matchFlowerCleanup",
                        "parkActiveAt",
                        "parkIdleAt"
                    }) menu.add(values.index(key));
            for (int i = 0; i < values.rows.length; i++) {
                String key = values.rows[i].key;
                if (menu.contains(i)
                        || key.equals("execution")
                        || key.equals("collection.intake")
                        || key.equals("firstFeed")
                        || key.equals("firstWindow")) continue;
                if (secondary && key.startsWith("park2")) continue;
                menu.add(i);
            }
        }
        int[] order = new int[menu.size()];
        for (int i = 0; i < order.length; i++) order[i] = menu.get(i);
        return order;
    }

    double turnPower() {
        return values.get("turnPower");
    }

    double launcherSpeed() {
        return values.get("launcher");
    }

    double travelPower() {
        return values.get("matchTravelPower");
    }

    double entryForwardCm() {
        return values.get("collectionEntryForward");
    }

    double entryLeftCm() {
        return values.get("collectionEntryLeft") + hiveLeftCm();
    }

    // Calibration uses the saved side row. Each match starts with a fresh driver choice.
    private static final int USE_PROFILE = -1, DETECT = -2;
    private int matchAlliance = USE_PROFILE;

    public void beginMatchSetup() {
        matchAlliance = 0;
    }

    public void selectMatchAlliance(boolean blue) {
        matchAlliance = blue ? 2 : 1;
    }

    public boolean needsMatchAlliance() {
        return matchAlliance == 0;
    }

    /**
     * v62: START was pressed with no alliance chosen. Sitting still scores nothing, so let the
     * camera pick our cell, as calibration's Side AUTO does. INIT still asks for the choice.
     */
    public void detectMatchAlliance() {
        matchAlliance = DETECT;
    }

    public int side() {
        return matchAlliance == USE_PROFILE
                ? (int) values.get("side")
                : matchAlliance == DETECT ? 0 : matchAlliance;
    }

    public static final class Node {
        public final String name;
        public final double x, y, h, power, seconds;
        public final boolean turn, collect;

        /**
         * Short flower swing: brakes later and ramps faster (PollenHiveMotion.SWING_*), so the
         * swing power setting is actually reached on a 1-3 in leg.
         */
        public final boolean swing;

        Node(
                String name,
                double x,
                double y,
                double h,
                double power,
                boolean turn,
                boolean collect,
                double seconds) {
            this(name, x, y, h, power, turn, collect, seconds, false);
        }

        Node(
                String name,
                double x,
                double y,
                double h,
                double power,
                boolean turn,
                boolean collect,
                double seconds,
                boolean swing) {
            this.name = name;
            this.x = x;
            this.y = y;
            this.h = Math.toRadians(h);
            this.power = power;
            this.turn = turn;
            this.collect = collect;
            this.seconds = seconds;
            this.swing = swing;
        }
    }

    private Node transit(String name, double xCm, double yCm, double power) {
        return new Node(name, xCm / 2.54, yCm / 2.54, 0, power, false, false, 0);
    }

    double shotX() {
        return values.get(SHOT_AWAY);
    }

    double shotY() {
        return values.get(SHOT_LEFT);
    }

    double shotHeading() {
        double cellLeft =
                secondary ? PollenFieldGeometry.cellLeftOfStartInches(true) : hiveLeftCm() / 2.54;
        return Math.toRadians(
                PollenFieldGeometry.aimDegrees(shotX(), shotY(), values.get(AIM_LEFT), cellLeft));
    }

    /**
     * Angled mode: the primary drives one straight leg from the start to the shot spot (no turn;
     * the aim turn happens there, clear of the wall).
     */
    public Node[] toShot() {
        // Secondary (v41): its start is 1 in from the flower, so it backs straight off the wall
        // first (clear of the flower at about 5 in), then slides to the spot.
        if (secondary)
            return new Node[] {
                transit("CLEAR END WALL", shotX() * 2.54, 0, travelPower()),
                heading(
                        transit("TO SHOT SPOT", shotX() * 2.54, shotY() * 2.54, travelPower()),
                        aimOnTheWay())
            };
        return new Node[] {transit("TO SHOT SPOT", shotX() * 2.54, shotY() * 2.54, travelPower())};
    }

    /**
     * v73: the secondary turns to its shot heading while it slides to the spot, not after it. A leg
     * further than 12 degrees off its heading only turns, so a bigger aim still turns at the spot.
     */
    static final double AIM_ON_THE_WAY_DEG = 11;

    private double aimOnTheWay() {
        return secondary && Math.abs(Math.toDegrees(shotHeading())) <= AIM_ON_THE_WAY_DEG
                ? shotHeading()
                : 0;
    }

    /** Seconds to turn between the shot heading and straight (0 when not angled). */
    double aimTurnSeconds() {
        return PollenOdometryDrive.turnPlannedSeconds(Math.toDegrees(shotHeading()), turnPower());
    }

    /**
     * Route heading (radians) with the intake toward what it picks up: the end wall, or for the
     * side flower a quarter turn from there, toward the side wall on the left.
     */
    public double collectHeading() {
        return !secondary
                ? PollenFacing.COLLECT_HEADING_RAD - Math.PI / 2
                : PollenFacing.COLLECT_HEADING_RAD;
    }

    public Node[] collectionOutbound() {
        Node[] legs = {
            transit("ALIGN WITH FLOWER", entryForwardCm(), entryLeftCm(), travelPower())
        };
        if (collectHeading() == 0) return legs;
        return withTurn(
                legs,
                shotX(),
                shotY(),
                shotHeading(),
                0,
                collectHeading(),
                "TURN INTAKE TO WALL",
                0);
    }

    public Node[] collectionReturn(double x, double y) {
        return collectionReturn(x, y, collectHeading());
    }

    public Node[] collectionReturn(double x, double y, double h) {
        // Back straight out of the flower before turning toward the hive.
        double forward = secondary ? Math.max(x * 2.54, entryForwardCm()) : x * 2.54;
        double left = secondary ? y * 2.54 : Math.min(y * 2.54, entryLeftCm());
        Node[] legs = {
            transit("CLEAR COLLECTION SITE", forward, left, travelPower()),
            transit("RETURN SHOOT POSITION", shotX() * 2.54, shotY() * 2.54, travelPower())
        };
        boolean turned =
                collectHeading() != 0
                        && Math.abs(PollenOdometryDrive.wrap(h - collectHeading()))
                                < Math.abs(collectHeading()) / 2;
        if (!turned) return legs;
        return withTurn(legs, x, y, h, collectHeading(), aimOnTheWay(), "TURN SHOOTER TO HIVE", 1);
    }

    /**
     * v58 turnaround: legs before the turn keep heading fromH, the turn happens in place, the legs
     * after it use toH. The turn goes at the first point along the legs (every inch, from the start
     * of leg firstLeg; the start of leg 0 is (x0, y0)) where a full turn's footprint fits. A leg
     * that is cut there ends at that point and goes on after the turn. Refuse an impossible turn at
     * INIT or stop on a live route fault. Never append an unchecked turn at the end of a leg. A
     * turn at (x0, y0) itself first settles exactly there (TO TURN SPOT, heading h0): a robot that
     * shot from up to 3 in off the spot would otherwise fail the turn's 1 in position check.
     */
    private Node[] withTurn(
            Node[] legs,
            double x0,
            double y0,
            double h0,
            double fromH,
            double toH,
            String name,
            int firstLeg) {
        List<Node> out = new ArrayList<>();
        double px = x0, py = y0;
        boolean turned = false;
        for (int i = 0; i < legs.length; i++) {
            Node n = legs[i];
            if (!turned && i >= firstLeg) {
                double length = Math.hypot(n.x - px, n.y - py);
                int steps = Math.max(1, (int) Math.ceil(length));
                for (int j = 0; j <= steps && !turned; j++) {
                    double t = (double) j / steps,
                            tx = px + (n.x - px) * t,
                            ty = py + (n.y - py) * t;
                    if (!turnFits(tx, ty)) continue;
                    if (j > 0)
                        out.add(
                                new Node(
                                        n.name,
                                        tx,
                                        ty,
                                        Math.toDegrees(fromH),
                                        n.power,
                                        false,
                                        n.collect,
                                        0,
                                        n.swing));
                    else if (i == 0)
                        out.add(
                                new Node(
                                        "TO TURN SPOT",
                                        tx,
                                        ty,
                                        Math.toDegrees(h0),
                                        n.power,
                                        false,
                                        false,
                                        0));
                    out.add(
                            new Node(
                                    name,
                                    tx,
                                    ty,
                                    Math.toDegrees(toH),
                                    turnAroundPower(),
                                    true,
                                    false,
                                    0));
                    turned = true;
                    if (j == steps) {
                        px = n.x;
                        py = n.y;
                        n = null;
                    }
                }
            }
            if (n != null) out.add(heading(n, turned ? toH : fromH));
            if (n != null || !turned) {
                px = legs[i].x;
                py = legs[i].y;
            }
        }
        if (!turned)
            throw new IllegalArgumentException(name + ": no room to turn with drift allowance");
        return out.toArray(new Node[0]);
    }

    /**
     * v58: the collection turnarounds cost about two 180 degree turns per trip, so they turn at
     * least this hard (the Turn power row, if higher). A GUESS: watch the first turnarounds.
     */
    static final double TURN_AROUND_MIN_POWER = .6;

    double turnAroundPower() {
        return Math.max(turnPower(), TURN_AROUND_MIN_POWER);
    }

    /**
     * Legs that all face the hive, for a robot now facing h (radians): turn at the first point
     * along them with room (TURN TO PARK). With no room anywhere, keep facing h and drive them
     * anyway: a crooked park beats none.
     */
    Node[] turnFirst(Node[] legs, double x, double y, double h) {
        if (legs.length == 0) return legs;
        try {
            return withTurn(legs, x, y, h, h, 0, "TURN TO PARK", 0);
        } catch (IllegalArgumentException noRoom) {
            return atHeading(legs, h);
        }
    }

    static Node[] atHeading(Node[] legs, double h) {
        List<Node> out = new ArrayList<>();
        for (Node n : legs) if (!n.turn) out.add(heading(n, h));
        return out.toArray(new Node[0]);
    }

    static Node[] limitPower(Node[] legs, double power) {
        Node[] out = new Node[legs.length];
        for (int i = 0; i < legs.length; i++) {
            Node n = legs[i];
            out[i] =
                    new Node(
                            n.name,
                            n.x,
                            n.y,
                            Math.toDegrees(n.h),
                            Math.min(n.power, power),
                            n.turn,
                            n.collect,
                            n.seconds,
                            n.swing);
        }
        return out;
    }

    private static Node heading(Node n, double h) {
        return new Node(
                n.name,
                n.x,
                n.y,
                Math.toDegrees(h),
                n.power,
                n.turn,
                n.collect,
                n.seconds,
                n.swing);
    }

    /**
     * A full turn in place at (x, y) inches from START keeps the footprint off every wall, the seam
     * and the field obstacles (the same checker as the routes).
     */
    boolean turnFits(double x, double y) {
        // The corners of an 18 in square sweep a circle. Allow the entire permitted drift too.
        double radius =
                PollenFieldGeometry.ROBOT_HALF_INCHES * Math.sqrt(2)
                        + PollenHiveMotion.TURN_DRIFT_IN;
        try {
            checkRouteExtent(x, y, radius, "TURN AROUND");
            return true;
        } catch (IllegalArgumentException ex) {
            return false;
        }
    }

    /**
     * Budget to reach the first pickup and get back to the park route. Even a partial collection
     * helps TeleOp. No charge for a complete drain, aim or second volley. Allow time for the first
     * lateral flower stroke.
     */
    double pickupTripSeconds() {
        Node[] out = collectionOutbound();
        Node entry = out[out.length - 1];
        double travel = Math.max(clearOutSeconds(), planned(out, shotX(), shotY()));
        double back =
                parkApproachSeconds(
                        collectionReturn(entry.x, entry.y), entry.x, entry.y, collectHeading());
        return travel + 3.5 + back;
    }

    double collectionEstimate() {
        double process =
                6.9
                        + (values.get("matchFlowerShakes") - 2) * 1.4
                        + (values.get("matchFlowerCleanup") - 1) * 1.05;
        PollenHiveSettings.Values tuning = collectionSettings();
        double insertion = tuning.get("gap") - tuning.get("back");
        double exitX = (entryForwardCm() - (secondary ? insertion : 0)) / 2.54;
        double exitY = (entryLeftCm() + (secondary ? 0 : insertion)) / 2.54;
        return planned(collectionOutbound(), shotX(), shotY())
                + process
                + planned(collectionReturn(exitX, exitY), exitX, exitY)
                + 2 * aimTurnSeconds()
                + .5;
    }

    PollenHiveSettings.Values collectionSettings() {
        PollenHiveSettings.Values settings = PollenCollectionSequence.settings(plan.flower);
        for (PollenHiveSettings.Row row : values.rows) {
            if (row.key.startsWith(COLLECTION_PREFIX))
                settings.set(row.key.substring(COLLECTION_PREFIX.length()), values.get(row.key));
        }
        settings.set("shakes", values.get("matchFlowerShakes"));
        settings.set("repeats", values.get("matchFlowerCleanup"));
        return settings;
    }

    double clearOutSeconds() {
        return values.get("clearOut");
    }

    double feedPauseFraction() {
        return values.get("feedPausePct") / 100;
    }

    double feedDuration(boolean second, boolean match) {
        if (!match) return values.get("firstFeed");
        return values.get(second ? "matchSecondFeed" : "matchFirstFeed");
    }

    boolean parkEnabled() {
        return values.get("park") != 0;
    }

    double collectionParkSeconds() {
        return Math.max(
                values.get("matchParkSeconds"),
                planned(collectionPark(), shotX(), shotY()) + aimTurnSeconds());
    }

    double parkMargin() {
        return 30 - activeParkAt();
    }

    double activeParkAt() {
        return values.get("parkActiveAt");
    }

    double idleParkAt() {
        return Math.min(activeParkAt(), values.get("parkIdleAt"));
    }

    boolean flowerDrainOff() {
        return values.get("matchFlowerCleanup") == 0;
    }

    public Node[] collectionPark() {
        if (!parkEnabled()) return new Node[0];
        Node slot =
                transit(
                        "PARK",
                        values.get("park3Forward"),
                        values.get("park3Left") + hiveLeftCm(),
                        travelPower());
        if (secondary) return new Node[] {slot};
        Node corner =
                transit(
                        "PARK CORNER",
                        values.get("park2Forward"),
                        values.get("park2Left") + hiveLeftCm(),
                        travelPower());
        return new Node[] {corner, slot};
    }

    public static double planned(Node[] nodes) {
        return planned(nodes, 0, 0);
    }

    /** Estimated seconds for nodes that start at (x, y) inches from START. */
    public static double planned(Node[] nodes, double startX, double startY) {
        return planned(nodes, startX, startY, 0);
    }

    /** Include time to settle each remaining leg, including a turn already in progress. */
    static double parkApproachSeconds(Node[] legs, double x, double y, double h) {
        return planned(legs, x, y, h) + legs.length * PARK_SETTLE_PER_LEG;
    }

    private static double planned(Node[] nodes, double startX, double startY, double h) {
        double x = startX, y = startY, total = 0;
        for (Node n : nodes) {
            if (n.seconds > 0) total += n.seconds;
            else if (n.turn)
                total +=
                        PollenOdometryDrive.turnPlannedSeconds(
                                Math.toDegrees(PollenOdometryDrive.wrap(n.h - h)), n.power);
            else
                total +=
                        PollenOdometryDrive.plannedSeconds(
                                Math.hypot(n.x - x, n.y - y) * 2.54, n.power);
            x = n.x;
            y = n.y;
            h = n.h;
        }
        return total + nodes.length * .04;
    }

    /** Keep the chosen role and alliance. Repairs apply to this run only. */
    List<String> prepareMatch(boolean haveDrainer) {
        List<String> warnings = new ArrayList<>();
        if (needsMatchAlliance()) {
            detectMatchAlliance();
            warnings.add(
                    "No alliance chosen. Camera picks the cell. TeleOp keeps the saved alliance.");
        }
        try {
            validateForStart(true);
        } catch (IllegalArgumentException ex) {
            values.resetAll();
            warnings.add("Invalid route (" + ex.getMessage() + "). Using the default route.");
        }
        if (!haveDrainer) {
            values.set("matchFlowerCleanup", 0);
            warnings.add("Missing drainer. Shoot and park without a flower trip.");
        }
        return warnings;
    }

    void validateForStart(boolean collectionMatch) {
        if (needsMatchAlliance())
            throw new IllegalArgumentException("Choose alliance: D-pad LEFT red / RIGHT blue");
        validate(collectionMatch);
    }

    void validate(boolean match) {
        for (PollenHiveSettings.Row row : values.rows) {
            double value = values.get(row.key);
            if (!Double.isFinite(value) || value < row.min || value > row.max)
                throw new IllegalArgumentException("Invalid " + row.label);
        }
        if (!match) return;
        if (secondary && entryLeftCm() >= 0)
            throw new IllegalArgumentException("End flower must be to the right");
        PollenCollectionSequence.validate(plan.flower, collectionSettings());
        checkPark(toShot(), 0, 0);
        // The aim turn happens at the spot: the turned footprint must clear the wall.
        for (int d = 0; d <= Math.ceil(Math.abs(Math.toDegrees(shotHeading()))); d++)
            checkFootprint(
                    shotX(),
                    shotY(),
                    Math.copySign(
                            Math.min(Math.toRadians(d), Math.abs(shotHeading())), shotHeading()),
                    "AIM TURN");
        checkPark(collectionPark(), shotX(), shotY());
        checkPark(collectionOutbound(), shotX(), shotY());
        collectionEstimate(); // validate the nominal return turn too
    }

    /**
     * v82: driving these legs from (x, y) inches keeps the footprint off the walls and obstacles.
     */
    boolean pathClear(Node[] legs, double x, double y) {
        try {
            checkPark(legs, x, y);
            return true;
        } catch (IllegalArgumentException blocked) {
            return false;
        }
    }

    private void checkPark(Node[] nodes, double x, double y) {
        for (Node n : nodes) {
            int steps = Math.max(1, (int) Math.ceil(Math.hypot(n.x - x, n.y - y) / .1));
            for (int j = 0; j <= steps; j++) {
                double t = (double) j / steps, f = x + (n.x - x) * t, l = y + (n.y - y) * t;
                checkFootprint(f, l, 0, n.name);
            }
            x = n.x;
            y = n.y;
        }
    }

    private void checkFootprint(double f, double l, double h, String label) {
        checkRouteExtent(f, l, 9 * (Math.abs(Math.cos(h)) + Math.abs(Math.sin(h))), label);
    }

    private void checkRouteExtent(double f, double l, double extent, String label) {
        double x = secondary ? PollenFieldGeometry.SUPPORT_START_X_INCHES + l : startXInches() - l;
        double z =
                secondary
                        ? PollenFieldGeometry.supportStartZInches() + f
                        : PollenFieldGeometry.END_WALL_INCHES - 9 - f;
        checkExtent(x, z, extent, label);
    }

    private static void checkExtent(double x, double z, double extent, String label) {
        if (x - extent < -70.585 - 1e-7
                || x + extent > 1e-7
                || z + extent > 70.585 + 1e-7
                || z - extent < -70.585)
            throw new IllegalArgumentException(label + ": footprint crosses wall/midline");
        // Conservative axis-aligned bounding box of the rotated robot against saved CAD envelopes.
        double[][] obstacles = {
            {-24.729, 24.742, -25.071, 25.071},
            {-71.794, -65.630, 20.058, 26.727},
            {-26.727, -20.058, -71.794, -65.630}
        };
        for (double[] b : obstacles)
            if (x + extent > b[0] && x - extent < b[1] && z + extent > b[2] && z - extent < b[3])
                throw new IllegalArgumentException(label + ": footprint intersects field obstacle");
    }

    /** Every setting with its key, for the robot log. */
    @Override
    public String toString() {
        StringBuilder b = new StringBuilder();
        for (PollenHiveSettings.Row row : values.rows) {
            if (b.length() > 0) b.append(", ");
            b.append(row.key)
                    .append('=')
                    .append(row.key.equals("side") ? side() : values.get(row.key));
        }
        return b.toString();
    }
}
