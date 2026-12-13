package org.firstinspires.ftc.teamcode.pollen;

/** PollenBot TeleOp INIT menu: launcher speed, spin-up time, agitator feed power, drive power,
 * Circle's aim and distance shot, the controller light's green range (PollenShotLight), the
 * agitator back-off (PollenAgitatorBackOff), the launcher's P and F gains and battery correction
 * (PollenLauncherPidf), and optional drainer settings. Pure Java, no hardware calls. Defaults come
 * from the TeleOp's own constants and PollenConfig. */
public final class PollenTeleOpTuning {
    public enum Row { LAUNCHER, SPINUP, AGITATOR, DRIVE, DRAINER_UP, DRAINER_DOWN, DRAINER_STEP, DRAINER_CLEAR, AIM_LEFT, INTAKE_AGITATOR,
        CIRCLE_FEED, CIRCLE_BASE, CIRCLE_SLOPE, CIRCLE_DISTANCE, LIGHT_NEAR, LIGHT_FAR,
        BACKOFF, LAUNCHER_P, LAUNCHER_F, F_COMP, DRAIN_AGITATOR, DRAIN_REVERSE }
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
    public static final double MIN_LAUNCHER = 500, MAX_LAUNCHER = 2500, LAUNCHER_STEP = 20;
    public static final double MIN_SPINUP = 0, MAX_SPINUP = 6, SPINUP_STEP = .5;
    public static final double MIN_AGITATOR = .10, MAX_AGITATOR = 1.0, AGITATOR_STEP = .05;
    public static final double MIN_DRIVE = .20, MAX_DRIVE = 1.0, DRIVE_STEP = .05;
    /** Circle shot rows (PollenCircleShot, PollenConfig.CIRCLE_*): feed seconds (0 = aim only),
     * base speed, ticks/s added per inch beyond the base distance, and the base distance. */
    public static final double MAX_CIRCLE_FEED = 6, CIRCLE_FEED_STEP = .5;
    public static final double CIRCLE_BASE_STEP = 20;
    public static final double MAX_CIRCLE_SLOPE = 40, CIRCLE_SLOPE_STEP = 1;
    public static final double MIN_CIRCLE_DISTANCE = 20, MAX_CIRCLE_DISTANCE = 100, CIRCLE_DISTANCE_STEP = 1;
    /** Controller light green range, camera inches (PollenShotLight). */
    public static final double MIN_LIGHT_IN = 20, MAX_LIGHT_IN = 100, LIGHT_STEP = 1;
    /** Launcher gains (PollenLauncherPidf). Steps are small enough to A/B in Calibration Launcher. */
    public static final double MAX_P = 200, P_STEP = 5, MAX_F = 40, F_STEP = .5;

    public static final double DEFAULT_DRAINER_UP = PollenDrainer.UP, DEFAULT_DRAINER_DOWN = PollenDrainer.DOWN, DEFAULT_DRAINER_STEP = .01;
    public static final double DRAINER_POSITION_INCREMENT = .01, DRAINER_STEP_INCREMENT = .002;
    public static final double MIN_DRAINER_STEP = .002, MAX_DRAINER_STEP = 1;

    /** Drain options: ON by default since v77 (drive team, 2026-12-12). Both OFF = draining as in v73. */
    public static final boolean DEFAULT_DRAIN_AGITATOR = true, DEFAULT_DRAIN_REVERSE = true;

    /** Process-local memory between INITs, cleared by a Robot Controller app restart. */
    public static final class Snapshot {
        private final double launcher, spinup, agitator, drive, drainerUp, drainerDown, drainerStep, aimLeft;
        private final double circleFeed, circleBase, circleSlope, circleDistance;
        private final double lightNear, lightFar, backOff, p, f, intakeAgitator;
        private final boolean fComp, drainAgitator, drainReverse;
        private Snapshot(double launcher, double spinup, double agitator, double drive,
                double drainerUp, double drainerDown, double drainerStep, double aimLeft,
                double circleFeed, double circleBase, double circleSlope, double circleDistance,
                double lightNear, double lightFar, double backOff, double p, double f, boolean fComp, double intakeAgitator,
                boolean drainAgitator, boolean drainReverse) {
            this.drainAgitator = drainAgitator; this.drainReverse = drainReverse;
            this.intakeAgitator = intakeAgitator;
            this.lightNear = lightNear; this.lightFar = lightFar; this.backOff = backOff;
            this.p = p; this.f = f; this.fComp = fComp;
            this.aimLeft = aimLeft;
            this.circleFeed = circleFeed; this.circleBase = circleBase;
            this.circleSlope = circleSlope; this.circleDistance = circleDistance;
            this.launcher = launcher;
            this.spinup = spinup;
            this.agitator = agitator;
            this.drive = drive;
            this.drainerUp = drainerUp;
            this.drainerDown = drainerDown;
            this.drainerStep = drainerStep;
        }
    }

    private final double defaultLauncher, defaultSpinup, defaultAgitator;
    private double clearance = PollenDrainer.CLEAR_PERCENT;
    private double launcher, spinup, agitator, drive;
    private double drainerUp, drainerDown, drainerStep, aimLeft;
    private double circleFeed, circleBase, circleSlope, circleDistance;
    private double lightNear, lightFar, backOff, p, f, intakeAgitator;
    private boolean fComp, drainAgitator, drainReverse;
    private final boolean drainerEnabled;
    /** The rows this menu shows, in screen order. */
    private Row[] menu;
    private Row selected = Row.LAUNCHER;
    private boolean locked;
    private final boolean[] previous = new boolean[5];

    /** @param defaultTarget launcher ticks/s; @param defaultSpinupSeconds launcher-only time before
     * feeding; @param defaultAgitatorPower agitator power while feeding. */
    public PollenTeleOpTuning(double defaultTarget, double defaultSpinupSeconds, double defaultAgitatorPower,
            Snapshot remembered) {
        this(defaultTarget, defaultSpinupSeconds, defaultAgitatorPower, remembered, false);
    }

    /** Enable the extra drainer rows only in PollenBot, which has the servo. */
    public PollenTeleOpTuning(double defaultTarget, double defaultSpinupSeconds, double defaultAgitatorPower,
            Snapshot remembered, boolean drainerEnabled) {
        this.drainerEnabled = drainerEnabled;
        if (!Double.isFinite(defaultTarget) || defaultTarget < MIN_LAUNCHER || defaultTarget > MAX_LAUNCHER
                || !Double.isFinite(defaultSpinupSeconds) || defaultSpinupSeconds < MIN_SPINUP
                || defaultSpinupSeconds > MAX_SPINUP || !Double.isFinite(defaultAgitatorPower)
                || defaultAgitatorPower < MIN_AGITATOR || defaultAgitatorPower > MAX_AGITATOR)
            throw new IllegalArgumentException("Invalid TeleOp launcher defaults");
        defaultLauncher = defaultTarget;
        defaultSpinup = defaultSpinupSeconds;
        defaultAgitator = defaultAgitatorPower;
        launcher = remembered == null ? defaultTarget : remembered.launcher;
        spinup = remembered == null ? defaultSpinupSeconds : remembered.spinup;
        agitator = remembered == null ? defaultAgitatorPower : remembered.agitator;
        drive = remembered == null ? MAX_DRIVE : remembered.drive;
        drainerUp = remembered == null ? DEFAULT_DRAINER_UP : remembered.drainerUp;
        drainerDown = remembered == null ? DEFAULT_DRAINER_DOWN : remembered.drainerDown;
        drainerStep = remembered == null ? DEFAULT_DRAINER_STEP : remembered.drainerStep;
        aimLeft = remembered == null ? PollenConfig.AIM_TARGET_LEFT_IN : remembered.aimLeft;
        circleFeed = remembered == null ? PollenConfig.CIRCLE_FEED_SECONDS : remembered.circleFeed;
        circleBase = remembered == null ? PollenConfig.CIRCLE_BASE_TPS : remembered.circleBase;
        circleSlope = remembered == null ? PollenConfig.CIRCLE_TICKS_PER_IN : remembered.circleSlope;
        circleDistance = remembered == null ? PollenConfig.CIRCLE_BASE_DISTANCE_IN : remembered.circleDistance;
        lightNear = remembered == null ? PollenShotLight.DEFAULT_NEAR_IN : remembered.lightNear;
        lightFar = remembered == null ? PollenShotLight.DEFAULT_FAR_IN : remembered.lightFar;
        backOff = remembered == null ? 0 : remembered.backOff;
        intakeAgitator = remembered == null ? PollenConfig.AGITATOR_INTAKE_POWER : remembered.intakeAgitator;
        p = remembered == null ? PollenLauncherPidf.P : remembered.p;
        f = remembered == null ? PollenLauncherPidf.F : remembered.f;
        fComp = remembered != null && remembered.fComp;
        drainAgitator = remembered == null ? DEFAULT_DRAIN_AGITATOR : remembered.drainAgitator;
        drainReverse = remembered == null ? DEFAULT_DRAIN_REVERSE : remembered.drainReverse;
        menu = drainerEnabled ? POLLENBOT_MENU : LAUNCHER_MENU;
    }

    /** Servo-only menu for PollenDrainerTest; shares the TeleOp defaults and edit rules. */
    public static PollenTeleOpTuning drainerOnly(Snapshot remembered) {
        PollenTeleOpTuning tuning = new PollenTeleOpTuning(PollenConfig.TELEOP_LAUNCHER_TARGET_VELOCITY,
                PollenConfig.LAUNCHER_SPINUP_SECONDS, PollenConfig.AGITATOR_FEED_POWER, remembered, true);
        tuning.menu = DRAINER_MENU;
        tuning.selected = Row.DRAINER_UP;
        return tuning;
    }

    /** D-pad UP/DOWN selects, LEFT/RIGHT edits, reset restores defaults. Tap/release; no repeat. */
    public void update(boolean up, boolean down, boolean left, boolean right, boolean reset) {
        if (locked) return;
        boolean[] keys = {up, down, left, right, reset};
        if (reset) {
            if (!previous[4]) { launcher = defaultLauncher; spinup = defaultSpinup; agitator = defaultAgitator; drive = MAX_DRIVE;
                clearance = PollenDrainer.CLEAR_PERCENT;
                drainerUp = DEFAULT_DRAINER_UP; drainerDown = DEFAULT_DRAINER_DOWN; drainerStep = DEFAULT_DRAINER_STEP;
                aimLeft = PollenConfig.AIM_TARGET_LEFT_IN;
                circleFeed = PollenConfig.CIRCLE_FEED_SECONDS; circleBase = PollenConfig.CIRCLE_BASE_TPS;
                circleSlope = PollenConfig.CIRCLE_TICKS_PER_IN; circleDistance = PollenConfig.CIRCLE_BASE_DISTANCE_IN;
                lightNear = PollenShotLight.DEFAULT_NEAR_IN; lightFar = PollenShotLight.DEFAULT_FAR_IN;
                intakeAgitator = PollenConfig.AGITATOR_INTAKE_POWER;
                drainAgitator = DEFAULT_DRAIN_AGITATOR; drainReverse = DEFAULT_DRAIN_REVERSE;
                backOff = 0; p = PollenLauncherPidf.P; f = PollenLauncherPidf.F; fComp = false;
            }
        } else {
            int n = menu.length, at = position(selected);
            if (up && !down && !previous[0]) selected = menu[(at + n - 1) % n];
            if (down && !up && !previous[1]) selected = menu[(at + 1) % n];
            int sign = right && !left && !previous[3] ? 1 : left && !right && !previous[2] ? -1 : 0;
            if (sign != 0 && selected == Row.LAUNCHER) launcher = step(launcher, sign * LAUNCHER_STEP, MIN_LAUNCHER, MAX_LAUNCHER);
            if (sign != 0 && selected == Row.SPINUP) spinup = step(spinup, sign * SPINUP_STEP, MIN_SPINUP, MAX_SPINUP);
            if (sign != 0 && selected == Row.AGITATOR) agitator = step(agitator, sign * AGITATOR_STEP, MIN_AGITATOR, MAX_AGITATOR);
            if (sign != 0 && selected == Row.INTAKE_AGITATOR) intakeAgitator = step(intakeAgitator, sign * AGITATOR_STEP, 0, PollenConfig.AGITATOR_INTAKE_MAX);
            if (sign != 0 && selected == Row.DRIVE) drive = step(drive, sign * DRIVE_STEP, MIN_DRIVE, MAX_DRIVE);
            if (sign != 0 && selected == Row.DRAINER_UP) drainerUp = step(drainerUp, sign * DRAINER_POSITION_INCREMENT, 0, 1);
            if (sign != 0 && selected == Row.DRAINER_DOWN) drainerDown = step(drainerDown, sign * DRAINER_POSITION_INCREMENT, 0, 1);
            if (sign != 0 && selected == Row.AIM_LEFT) aimLeft = step(aimLeft, sign * PollenConfig.AIM_TARGET_STEP_IN,
                    -PollenConfig.AIM_TARGET_MAX_IN, PollenConfig.AIM_TARGET_MAX_IN);
            if (sign != 0 && selected == Row.CIRCLE_FEED) circleFeed = step(circleFeed, sign * CIRCLE_FEED_STEP, 0, MAX_CIRCLE_FEED);
            if (sign != 0 && selected == Row.CIRCLE_BASE) circleBase = step(circleBase, sign * CIRCLE_BASE_STEP, MIN_LAUNCHER, PollenCircleShot.MAX_TPS);
            if (sign != 0 && selected == Row.CIRCLE_SLOPE) circleSlope = step(circleSlope, sign * CIRCLE_SLOPE_STEP, 0, MAX_CIRCLE_SLOPE);
            if (sign != 0 && selected == Row.CIRCLE_DISTANCE) circleDistance = step(circleDistance, sign * CIRCLE_DISTANCE_STEP,
                    MIN_CIRCLE_DISTANCE, MAX_CIRCLE_DISTANCE);
            if (sign != 0 && selected == Row.LIGHT_NEAR) lightNear = step(lightNear, sign * LIGHT_STEP, MIN_LIGHT_IN, MAX_LIGHT_IN);
            if (sign != 0 && selected == Row.LIGHT_FAR) lightFar = step(lightFar, sign * LIGHT_STEP, MIN_LIGHT_IN, MAX_LIGHT_IN);
            if (sign != 0 && selected == Row.BACKOFF) backOff = step(backOff, sign * PollenAgitatorBackOff.STEP_SECONDS, 0, PollenAgitatorBackOff.MAX_SECONDS);
            if (sign != 0 && selected == Row.LAUNCHER_P) p = step(p, sign * P_STEP, 0, MAX_P);
            if (sign != 0 && selected == Row.LAUNCHER_F) f = step(f, sign * F_STEP, 0, MAX_F);
            if (sign != 0 && selected == Row.F_COMP) fComp = sign > 0;
            if (sign != 0 && selected == Row.DRAIN_AGITATOR) drainAgitator = sign > 0;
            if (sign != 0 && selected == Row.DRAIN_REVERSE) drainReverse = sign > 0;
            if (sign != 0 && selected == Row.DRAINER_CLEAR) clearance = step(clearance, sign, 0, 100);
            if (sign != 0 && selected == Row.DRAINER_STEP) drainerStep = step(drainerStep, sign * DRAINER_STEP_INCREMENT, MIN_DRAINER_STEP, MAX_DRAINER_STEP);
        }
        System.arraycopy(keys, 0, previous, 0, keys.length);
    }

    private int position(Row row) {
        for (int i = 0; i < menu.length; i++) if (menu[i] == row) return i;
        return 0;
    }

    /** The rows this menu shows, in screen order. */
    public Row[] rows() { return menu.clone(); }

    private static double step(double value, double amount, double min, double max) {
        return Math.max(min, Math.min(max, Math.round((value + amount) * 1000.0) / 1000.0));
    }

    public double drainerUpPosition() { return drainerUp; }
    public double drainerDownPosition() { return drainerDown; }
    /** A nudge that reaches or passes a preset selects it. Between presets keep the last state. */
    public boolean drainerIsDown(double position, boolean wasDown) {
        if (drainerDown == drainerUp) return wasDown; // Only the toggle distinguishes equal presets.
        position = Math.round(position * 1000) / 1000.0; // Same precision as the INIT settings.
        if (wasDown) return drainerDown < drainerUp ? position < drainerUp : position > drainerUp;
        return drainerDown < drainerUp ? position <= drainerDown : position >= drainerDown;
    }

    public double drainerStep() { return drainerStep; }
    public void useArm(PollenDrainer arm) {
        if (locked) return;
        drainerUp = arm.up();
        drainerDown = arm.down();
        clearance = arm.percent();
    }

    /** Freeze the arm settings once at START. */
    public PollenDrainer arm() {
        PollenDrainer arm = new PollenDrainer();
        arm.values.set("up", drainerUp);
        arm.values.set("down", drainerDown);
        arm.values.set("clearPct", clearance);
        return arm;
    }

    /** Circle aims this many inches left of our hive cell's middle (negative = right). */
    public double aimTargetLeftIn() { return aimLeft; }
    public double launcherVelocity() { return launcher; }
    /** Circle shot: seconds of feeding (0 = Circle only aims), base speed (ticks/s), ticks/s added
     * per inch beyond the base distance, and the base distance (camera inches). */
    public double circleFeedSeconds() { return circleFeed; }
    public double circleBaseVelocity() { return circleBase; }
    public double circleTicksPerInch() { return circleSlope; }
    public double circleBaseDistanceIn() { return circleDistance; }
    /** The shot planner for these settings (and this menu's spin-up backup time). */
    public PollenCircleShot circleShot() {
        return new PollenCircleShot(circleBase, circleDistance, circleSlope, circleFeed, spinup);
    }
    /** Controller light: GREEN when the camera distance is from lightNearIn() to lightFarIn(). */
    public double lightNearIn() { return Math.min(lightNear, lightFar); }
    public double lightFarIn() { return Math.max(lightNear, lightFar); }
    /** Agitator back-off at each new spin-up, seconds (0 = off). */
    public double backOffSeconds() { return backOff; }
    public PollenAgitatorBackOff backOff() { return new PollenAgitatorBackOff(backOff); }
    /** Launcher velocity gains and whether F follows the battery (RIGHT = on, LEFT = off). */
    public double launcherP() { return p; }
    public double launcherF() { return f; }
    public boolean fBatteryComp() { return fComp; }
    public PollenLauncherPidf launcherPidf() { return new PollenLauncherPidf(p, f, fComp); }
    /** Longest wait, in seconds of R1, before feeding starts (sooner if up to speed). */
    public double spinupSeconds() { return spinup; }
    /** Agitator power while feeding (R1 held past the spin-up). */
    public double agitatorPower() { return agitator; }
    /** Agitator power at full right trigger while not feeding (v67). */
    /** L1 clears jams. While it is held the triggers can only push outward. */
    public static double triggerPower(double right, double left, boolean l1) {
        double power = right - left;
        return l1 ? Math.min(0, power) : power;
    }

    public double intakeAgitatorPower() { return intakeAgitator; }
    /** The agitator while not feeding: slow inward with the trigger, full power outward to clear a jam. */
    public double agitatorFromTrigger(double trigger) { return trigger > 0 ? trigger * intakeAgitator : trigger; }

    /** RIGHT = on, LEFT = off. With both off, draining works exactly as in v73. */
    public boolean drainAgitator() { return drainAgitator; }
    public boolean drainReverse() { return drainReverse; }
    /** L2 has to be squeezed this far before it counts, so a brushed trigger does not stop the drain. */
    static final double DRAIN_L2_MIN = .1;
    /** The drain agitator waits until the flywheel is slower than this, ticks/s (as in the autos). */
    static final double DRAIN_FLYWHEEL_SLOW_TPS = 300;

    /** Agitator power while not feeding. trigger = R2 - L2. With "Agitator on while draining" ON, the
     * lowered drainer also turns it at the intake setting without R2. Never while the launcher is
     * commanded or still turning (balls would go into the wheel), and L1 and L2 always win. */
    public double agitatorNotFeeding(double trigger, boolean drainerDown, boolean l1, double launcherTarget, double launcherVelocity) {
        double power = agitatorFromTrigger(trigger);
        boolean flywheelStopped = launcherTarget == 0 && Math.abs(launcherVelocity) < DRAIN_FLYWHEEL_SLOW_TPS;
        if (drainAgitator && drainerDown && flywheelStopped && !l1 && trigger > -DRAIN_L2_MIN) return Math.max(power, intakeAgitator);
        return power;
    }

    /** Intake roller power. A lowered drainer forces it fully in; with "L2 reverses roller while
     * draining" ON, L2 turns it out instead (not while feeding). */
    public double intakePower(double trigger, boolean drainerDown, boolean feeding, double feedBoost) {
        if (drainReverse && drainerDown && !feeding && trigger <= -DRAIN_L2_MIN) return trigger;
        return drainerDown ? 1.0 : Math.min(1.0, trigger + (feeding ? feedBoost : 0));
    }
    /** Multiplies all four wheel powers after the normal mecanum normalization. */
    public double driveScale() { return drive; }
    /** "Up to speed" means 96% of the target: 998 ticks/s for the TeleOp default 1040 (v70). */
    public double launcherReadyVelocity() { return launcher * PollenConfig.LAUNCHER_READY_FRACTION; }

    /** Feeding rule 1: the launcher's encoder says it is up to speed (PollenFeedRule). */
    public boolean launcherIsUpToSpeed(double measuredVelocity) {
        return PollenFeedRule.upToSpeed(measuredVelocity, launcher);
    }

    /** Feeding rule 2 (the backup): R1 has been held for the whole spin-up time, so feed even
     * if the encoder reading is wrong. This is the rule that fixed the October 24 stall. */
    public boolean spinUpTimeIsOver(double heldSeconds) { return PollenFeedRule.spinUpTimeIsOver(heldSeconds, spinup); }
    public boolean isDefault() {
        return launcher == defaultLauncher && spinup == defaultSpinup && agitator == defaultAgitator && drive == MAX_DRIVE
                && intakeAgitator == PollenConfig.AGITATOR_INTAKE_POWER
                && backOff == 0 && p == PollenLauncherPidf.P && f == PollenLauncherPidf.F && !fComp
                && (!drainerEnabled || (lightNear == PollenShotLight.DEFAULT_NEAR_IN && lightFar == PollenShotLight.DEFAULT_FAR_IN))
                && (!drainerEnabled || (clearance == PollenDrainer.CLEAR_PERCENT && drainerUp == DEFAULT_DRAINER_UP && drainerDown == DEFAULT_DRAINER_DOWN
                && drainerStep == DEFAULT_DRAINER_STEP
                && drainAgitator == DEFAULT_DRAIN_AGITATOR && drainReverse == DEFAULT_DRAIN_REVERSE && aimLeft == PollenConfig.AIM_TARGET_LEFT_IN
                && circleFeed == PollenConfig.CIRCLE_FEED_SECONDS && circleBase == PollenConfig.CIRCLE_BASE_TPS
                && circleSlope == PollenConfig.CIRCLE_TICKS_PER_IN && circleDistance == PollenConfig.CIRCLE_BASE_DISTANCE_IN));
    }
    public Row selected() { return selected; }
    public void lock() { locked = true; }
    public boolean locked() { return locked; }
    public Snapshot snapshot() {
        return new Snapshot(launcher, spinup, agitator, drive, drainerUp, drainerDown, drainerStep, aimLeft,
                circleFeed, circleBase, circleSlope, circleDistance, lightNear, lightFar, backOff, p, f, fComp, intakeAgitator, drainAgitator, drainReverse);
    }
}
