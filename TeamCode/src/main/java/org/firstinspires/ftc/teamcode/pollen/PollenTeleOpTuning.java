package org.firstinspires.ftc.teamcode.pollen;

import java.util.EnumMap;

/** One definition per INIT row. The three menus below choose which rows the driver sees. */
public final class PollenTeleOpTuning {
    public static final double MAX_P = 200, P_STEP = 5, MAX_F = 40, F_STEP = .5;

    public enum Row {
        // Label, default, step per press, minimum, maximum. Switches take just a default.
        LAUNCHER("Launcher ticks/s", PollenConfig.TELEOP_LAUNCHER_TARGET_VELOCITY, 20, 500, 2500),
        DRIVE("Drive power", 1, .05, .20, 1),
        INTAKE_AGITATOR("Agitator during intake (0 = off)", PollenConfig.AGITATOR_INTAKE_POWER,
                .05, 0, PollenConfig.AGITATOR_INTAKE_MAX),
        DRAIN_AGITATOR("Agitator on while draining", true),
        DRAIN_REVERSE("L2 reverses roller while draining", true),
        AIM_LEFT("Circle aim in left of center (- = right)", PollenConfig.AIM_TARGET_LEFT_IN,
                PollenConfig.AIM_TARGET_STEP_IN, -PollenConfig.AIM_TARGET_MAX_IN, PollenConfig.AIM_TARGET_MAX_IN),
        CIRCLE_FEED("Circle feed s (0 = aim only)", PollenConfig.CIRCLE_FEED_SECONDS, .5, 0, 6),
        CIRCLE_BASE("Circle base ticks/s", PollenConfig.CIRCLE_BASE_TPS, 20, 500, PollenCircleShot.MAX_TPS),
        CIRCLE_SLOPE("Circle ticks/s per inch", PollenConfig.CIRCLE_TICKS_PER_IN, 1, 0, 40),
        CIRCLE_DISTANCE("Circle base distance in", PollenConfig.CIRCLE_BASE_DISTANCE_IN, 1, 20, 100),
        LIGHT_NEAR("Light green from in", PollenShotLight.DEFAULT_NEAR_IN, 1, 20, 100),
        LIGHT_FAR("Light green to in", PollenShotLight.DEFAULT_FAR_IN, 1, 20, 100),
        SPINUP("Spin-up before feed s", PollenConfig.LAUNCHER_SPINUP_SECONDS, .5, 0, 6),
        AGITATOR("Agitator while feeding", PollenConfig.AGITATOR_FEED_POWER, .05, .10, 1),
        BACKOFF("Agitator back-off s (0 = off)", 0, PollenAgitatorBackOff.STEP_SECONDS, 0, PollenAgitatorBackOff.MAX_SECONDS),
        LAUNCHER_P("Launcher P", PollenLauncherPidf.P, P_STEP, 0, MAX_P),
        LAUNCHER_F("Launcher F", PollenLauncherPidf.F, F_STEP, 0, MAX_F),
        F_COMP("Launcher F follows battery", false),
        DRAINER_UP("Drainer up position", PollenDrainer.UP, .01, 0, 1),
        DRAINER_DOWN("Drainer down position", PollenDrainer.DOWN, .01, 0, 1),
        DRAINER_STEP("Drainer step", .01, .002, .002, 1),
        DRAINER_CLEAR("Shot clearance %", PollenDrainer.CLEAR_PERCENT, 1, 0, 100);

        final String label;
        final double initial, step, min, max;
        Row(String label, double initial, double step, double min, double max) {
            this.label = label;
            this.initial = initial;
            this.step = step;
            this.min = min;
            this.max = max;
        }
        Row(String label, boolean on) { this(label, on ? 1 : 0, 1, 0, 1); }

        String display(double value) {
            if (this == F_COMP || this == DRAIN_AGITATOR || this == DRAIN_REVERSE)
                return value == 0 ? "OFF" : "ON";
            if (this == DRIVE) return Math.round(100 * value) + "%";
            if (value == Math.rint(value)) return Long.toString(Math.round(value));
            return Double.toString(value);
        }
    }

    /** PollenBot menu order (match 2): the rows a driver checks or might change first, then the rows
     * nobody changes at an event. The INIT screen lists them in this order too (rows()). */
    private static final Row[] POLLENBOT_MENU = { Row.LAUNCHER, Row.DRIVE,
            Row.INTAKE_AGITATOR, Row.DRAIN_AGITATOR, Row.DRAIN_REVERSE, Row.AIM_LEFT,
            Row.CIRCLE_FEED, Row.CIRCLE_BASE, Row.CIRCLE_SLOPE, Row.CIRCLE_DISTANCE, Row.LIGHT_NEAR, Row.LIGHT_FAR,
            Row.SPINUP, Row.AGITATOR, Row.BACKOFF, Row.LAUNCHER_P, Row.LAUNCHER_F, Row.F_COMP,
            Row.DRAINER_UP, Row.DRAINER_DOWN, Row.DRAINER_STEP };
    /** Calibration Launcher: everything that changes a volley, so P, F and back-off can be A/B tested. */
    private static final Row[] LAUNCHER_MENU = { Row.LAUNCHER, Row.SPINUP, Row.AGITATOR, Row.BACKOFF,
            Row.LAUNCHER_P, Row.LAUNCHER_F, Row.F_COMP, Row.INTAKE_AGITATOR };
    private static final Row[] DRAINER_MENU = { Row.DRAINER_UP, Row.DRAINER_DOWN, Row.DRAINER_CLEAR, Row.DRAINER_STEP };

    public static final class Snapshot {
        private final EnumMap<Row, Double> values;
        private Snapshot(EnumMap<Row, Double> current) { values = new EnumMap<>(current); }
    }

    private final EnumMap<Row, Double> defaults = new EnumMap<>(Row.class);
    private final EnumMap<Row, Double> values = new EnumMap<>(Row.class);
    private Row[] menu;
    private int cursor;
    private boolean locked;
    private boolean upWas, downWas, leftWas, rightWas, resetWas;

    public PollenTeleOpTuning(Snapshot remembered, boolean driving) {
        this(Row.LAUNCHER.initial, Row.SPINUP.initial, Row.AGITATOR.initial, remembered, driving);
    }

    public PollenTeleOpTuning(double target, double spinup, double feed, Snapshot remembered) {
        this(target, spinup, feed, remembered, false);
    }

    public PollenTeleOpTuning(double target, double spinup, double feed, Snapshot remembered, boolean driving) {
        for (Row row : Row.values()) defaults.put(row, row.initial);
        setDefault(Row.LAUNCHER, target);
        setDefault(Row.SPINUP, spinup);
        setDefault(Row.AGITATOR, feed);
        values.putAll(remembered == null ? defaults : remembered.values);
        menu = driving ? POLLENBOT_MENU : LAUNCHER_MENU;
    }

    private void setDefault(Row row, double value) {
        if (!Double.isFinite(value) || value < row.min || value > row.max)
            throw new IllegalArgumentException("Invalid default for " + row.label);
        defaults.put(row, value);
    }

    public static PollenTeleOpTuning drainerOnly(Snapshot remembered) {
        PollenTeleOpTuning tuning = new PollenTeleOpTuning(remembered, true);
        tuning.menu = DRAINER_MENU;
        return tuning;
    }

    /** One change per press. START locks all rows. */
    public void update(boolean up, boolean down, boolean left, boolean right, boolean reset) {
        if (locked) return;
        if (reset) {
            if (!resetWas) values.putAll(defaults);
        } else {
            if (up && !down && !upWas) cursor = (cursor + menu.length - 1) % menu.length;
            if (down && !up && !downWas) cursor = (cursor + 1) % menu.length;
            if (left && !right && !leftWas) edit(-1);
            if (right && !left && !rightWas) edit(1);
        }
        upWas = up;
        downWas = down;
        leftWas = left;
        rightWas = right;
        resetWas = reset;
    }

    private void edit(int sign) {
        Row row = selected();
        double next = Math.round((get(row) + sign * row.step) * 1000) / 1000.0;
        values.put(row, Math.max(row.min, Math.min(row.max, next)));
    }

    private double get(Row row) { return values.get(row); }
    public Row[] rows() { return menu.clone(); }
    public Row selected() { return menu[cursor]; }
    public void lock() { locked = true; }
    public boolean locked() { return locked; }
    public Snapshot snapshot() { return new Snapshot(values); }
    public boolean isDefault() { return values.equals(defaults); }

    public String display(Row row) {
        double value = get(row), normal = defaults.get(row);
        String flag = value == normal ? "" : "  ** CHANGED **";
        return row.display(value) + flag + " (default " + row.display(normal) + ")";
    }

    public double drainerUpPosition() { return get(Row.DRAINER_UP); }
    public double drainerDownPosition() { return get(Row.DRAINER_DOWN); }
    /** A nudge that reaches or passes a preset selects it. Between presets keep the last state. */
    public boolean drainerIsDown(double position, boolean wasDown) {
        double drainerDown = drainerDownPosition(), drainerUp = drainerUpPosition();
        if (drainerDown == drainerUp) return wasDown; // Only the toggle distinguishes equal presets.
        position = Math.round(position * 1000) / 1000.0; // Same precision as the INIT settings.
        if (wasDown) return drainerDown < drainerUp ? position < drainerUp : position > drainerUp;
        return drainerDown < drainerUp ? position <= drainerDown : position >= drainerDown;
    }

    public double drainerStep() { return get(Row.DRAINER_STEP); }
    public void useArm(PollenDrainer arm) {
        if (locked) return;
        values.put(Row.DRAINER_UP, arm.up());
        values.put(Row.DRAINER_DOWN, arm.down());
        values.put(Row.DRAINER_CLEAR, arm.percent());
    }

    /** Freeze the arm settings once at START. */
    public PollenDrainer arm() {
        PollenDrainer arm = new PollenDrainer();
        arm.values.set("up", drainerUpPosition());
        arm.values.set("down", drainerDownPosition());
        arm.values.set("clearPct", get(Row.DRAINER_CLEAR));
        return arm;
    }

    /** Circle aims this many inches left of our hive cell's middle (negative = right). */
    public double aimTargetLeftIn() { return get(Row.AIM_LEFT); }
    public double launcherVelocity() { return get(Row.LAUNCHER); }
    /** Circle shot: seconds of feeding (0 = Circle only aims), base speed (ticks/s), ticks/s added
     * per inch beyond the base distance, and the base distance (camera inches). */
    public double circleFeedSeconds() { return get(Row.CIRCLE_FEED); }
    public double circleBaseVelocity() { return get(Row.CIRCLE_BASE); }
    public double circleTicksPerInch() { return get(Row.CIRCLE_SLOPE); }
    public double circleBaseDistanceIn() { return get(Row.CIRCLE_DISTANCE); }
    /** The shot planner for these settings (and this menu's spin-up backup time). */
    public PollenCircleShot circleShot() {
        return new PollenCircleShot(get(Row.CIRCLE_BASE), get(Row.CIRCLE_DISTANCE), get(Row.CIRCLE_SLOPE), get(Row.CIRCLE_FEED), get(Row.SPINUP));
    }
    /** Controller light: GREEN when the camera distance is from lightNearIn() to lightFarIn(). */
    public double lightNearIn() { return Math.min(get(Row.LIGHT_NEAR), get(Row.LIGHT_FAR)); }
    public double lightFarIn() { return Math.max(get(Row.LIGHT_NEAR), get(Row.LIGHT_FAR)); }
    /** Agitator back-off at each new spin-up, seconds (0 = off). */
    public double backOffSeconds() { return get(Row.BACKOFF); }
    public PollenAgitatorBackOff backOff() { return new PollenAgitatorBackOff(get(Row.BACKOFF)); }
    /** Launcher velocity gains and whether F follows the battery (RIGHT = on, LEFT = off). */
    public double launcherP() { return get(Row.LAUNCHER_P); }
    public double launcherF() { return get(Row.LAUNCHER_F); }
    public boolean fBatteryComp() { return get(Row.F_COMP) != 0; }
    public PollenLauncherPidf launcherPidf() { return new PollenLauncherPidf(get(Row.LAUNCHER_P), get(Row.LAUNCHER_F), get(Row.F_COMP) != 0); }
    /** Longest wait, in seconds of R1, before feeding starts (sooner if up to speed). */
    public double spinupSeconds() { return get(Row.SPINUP); }
    /** Agitator power while feeding (R1 held past the spin-up). */
    public double agitatorPower() { return get(Row.AGITATOR); }
    /** L1 clears jams. While it is held the triggers can only push outward. */
    public static double triggerPower(double right, double left, boolean l1) {
        double power = right - left;
        return l1 ? Math.min(0, power) : power;
    }

    public double intakeAgitatorPower() { return get(Row.INTAKE_AGITATOR); }
    /** The agitator while not feeding: slow inward with the trigger, full power outward to clear a jam. */
    public double agitatorFromTrigger(double trigger) { return trigger > 0 ? trigger * get(Row.INTAKE_AGITATOR) : trigger; }

    /** RIGHT = on, LEFT = off. With both off, draining works exactly as in v73. */
    public boolean drainAgitator() { return get(Row.DRAIN_AGITATOR) != 0; }
    public boolean drainReverse() { return get(Row.DRAIN_REVERSE) != 0; }
    /** L2 has to be squeezed this far before it counts, so a brushed trigger does not stop the drain. */
    static final double DRAIN_L2_MIN = .1;
    /** The drain agitator waits until the flywheel is slower than this, ticks/s (as in the autos). */
    static final double DRAIN_FLYWHEEL_SLOW_TPS = PollenConfig.DRAIN_FLYWHEEL_SLOW_TPS;

    /** Agitator power while not feeding. trigger = R2 - L2. With "Agitator on while draining" ON, the
     * lowered drainer also turns it at the intake setting without R2. Never while the launcher is
     * commanded or still turning (balls would go into the wheel), and L1 and L2 always win. */
    public double agitatorNotFeeding(double trigger, boolean drainerDown, boolean l1, double launcherTarget, double launcherVelocity) {
        double power = agitatorFromTrigger(trigger);
        boolean flywheelStopped = launcherTarget == 0 && Math.abs(launcherVelocity) < DRAIN_FLYWHEEL_SLOW_TPS;
        if (get(Row.DRAIN_AGITATOR) != 0 && drainerDown && flywheelStopped && !l1 && trigger > -DRAIN_L2_MIN) return Math.max(power, get(Row.INTAKE_AGITATOR));
        return power;
    }

    /** Intake roller power. A lowered drainer forces it fully in; with "L2 reverses roller while
     * draining" ON, L2 turns it out instead (not while feeding). */
    public double intakePower(double trigger, boolean drainerDown, boolean feeding, double feedBoost) {
        if (get(Row.DRAIN_REVERSE) != 0 && drainerDown && !feeding && trigger <= -DRAIN_L2_MIN) return trigger;
        return drainerDown ? 1.0 : Math.min(1.0, trigger + (feeding ? feedBoost : 0));
    }
    /** Multiplies all four wheel powers after the normal mecanum normalization. */
    public double driveScale() { return get(Row.DRIVE); }
    /** "Up to speed" means 96% of the target: 998 ticks/s for the TeleOp default 1040 (v70). */
    public double launcherReadyVelocity() { return get(Row.LAUNCHER) * PollenConfig.LAUNCHER_READY_FRACTION; }

    /** Feeding rule 1: the launcher's encoder says it is up to speed (PollenFeedRule). */
    public boolean launcherIsUpToSpeed(double measuredVelocity) {
        return PollenFeedRule.upToSpeed(measuredVelocity, get(Row.LAUNCHER));
    }

    /** Feeding rule 2 (the backup): R1 has been held for the whole spin-up time, so feed even
     * if the encoder reading is wrong. This is the rule that fixed the October 24 stall. */
    public boolean spinUpTimeIsOver(double heldSeconds) { return PollenFeedRule.spinUpTimeIsOver(heldSeconds, get(Row.SPINUP)); }
}
