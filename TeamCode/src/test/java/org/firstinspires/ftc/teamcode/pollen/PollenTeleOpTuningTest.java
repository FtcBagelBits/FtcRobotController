package org.firstinspires.ftc.teamcode.pollen;

import static org.firstinspires.ftc.teamcode.pollen.PollenTeleOpTuning.Row.*;

/** PollenBot TeleOp INIT menu: defaults, edits, limits, memory, locking and the two feeding rules. */
public final class PollenTeleOpTuningTest {
    private static int checks;
    private static void check(boolean ok, String message) {
        checks++;
        if (!ok) throw new AssertionError(message);
    }
    private static void near(double actual, double expected, String message) {
        check(Math.abs(actual - expected) < 1e-9, message + ": " + actual + " != " + expected);
    }
    private static void release(PollenTeleOpTuning t) { t.update(false, false, false, false, false); }
    private static void tap(PollenTeleOpTuning t, int direction, int count) {
        for (int i = 0; i < count; i++) { t.update(false, false, direction < 0, direction > 0, false); release(t); }
    }
    private static void select(PollenTeleOpTuning t, PollenTeleOpTuning.Row row) {
        for (int i = 0; i < t.rows().length; i++) {
            if (t.selected() == row) return;
            t.update(false, true, false, false, false);
            release(t);
        }
        throw new AssertionError("No INIT row " + row);
    }

    public static void main(String[] args) {
        PollenTeleOpTuning t = new PollenTeleOpTuning(1250, PollenConfig.LAUNCHER_SPINUP_SECONDS,
                PollenConfig.AGITATOR_FEED_POWER, null, true);
        near(t.launcherVelocity(), 1250, "default launcher target is the TeleOp constant");
        near(t.spinupSeconds(), 3, "default spin-up is 3 s");
        near(t.agitatorPower(), 1, "agitator runs at full power while feeding by default");
        near(t.driveScale(), 1, "default drive power leaves sticks unchanged");
        check(t.isDefault() && t.selected() == LAUNCHER, "starts on launcher row with defaults");

        // Feeding starts at rule 1 (up to speed) OR rule 2 (spin-up time over); TeleOp ORs them.
        near(t.launcherReadyVelocity(), 1200, "up to speed is the original 1200 ticks/s");
        check(t.launcherIsUpToSpeed(1200) && t.launcherIsUpToSpeed(1300), "1200 and above is up to speed");
        check(!t.launcherIsUpToSpeed(1199) && !t.launcherIsUpToSpeed(0), "below 1200 is not");
        check(!t.launcherIsUpToSpeed(Double.NaN), "a bad reading never counts as up to speed");
        check(!t.spinUpTimeIsOver(0) && !t.spinUpTimeIsOver(2.99), "backup timer not over before 3 s");
        check(t.spinUpTimeIsOver(3) && t.spinUpTimeIsOver(10), "backup timer over from 3 s on");

        tap(t, 1, 3); near(t.launcherVelocity(), 1310, "launcher +20 per tap");
        near(t.launcherReadyVelocity(), 1257.6, "up-to-speed level follows the edited target");
        t.update(false, false, false, true, false); t.update(false, false, false, true, false);
        near(t.launcherVelocity(), 1330, "held button does not repeat"); release(t);
        t.update(false, false, true, true, false); near(t.launcherVelocity(), 1330, "opposite arrows cancel"); release(t);
        tap(t, 1, 100); near(t.launcherVelocity(), 2500, "launcher upper limit");
        tap(t, -1, 100); near(t.launcherVelocity(), 500, "launcher lower limit");

        select(t, SPINUP); near(t.launcherVelocity(), 500, "changing rows does not edit");
        tap(t, -1, 2); near(t.spinupSeconds(), 2, "spin-up -0.5 s per tap");
        check(t.spinUpTimeIsOver(2) && !t.spinUpTimeIsOver(1.99), "backup timer follows the edited spin-up");
        tap(t, -1, 20); near(t.spinupSeconds(), 0, "spin-up lower limit (feed at once)");
        check(t.spinUpTimeIsOver(0), "zero spin-up feeds with R1");
        tap(t, 1, 20); near(t.spinupSeconds(), 6, "spin-up upper limit");

        select(t, AGITATOR);
        tap(t, 1, 1); near(t.agitatorPower(), 1, "agitator cannot exceed full power");
        tap(t, -1, 2); near(t.agitatorPower(), .9, "agitator -0.05 per tap");
        tap(t, -1, 100); near(t.agitatorPower(), .1, "agitator lower limit");

        select(t, DRIVE);
        tap(t, 1, 1); near(t.driveScale(), 1, "drive cannot exceed 100%");
        tap(t, -1, 4); near(t.driveScale(), .8, "drive -5% per tap");
        tap(t, -1, 100); near(t.driveScale(), .2, "drive lower limit");
        t.update(false, true, false, false, false); release(t);
        select(t, LAUNCHER);
        check(!t.isDefault(), "changed settings reported");

        PollenTeleOpTuning kept = new PollenTeleOpTuning(1250, 3, 1, t.snapshot(), true);
        near(kept.launcherVelocity(), 500, "launcher kept for next INIT");
        near(kept.spinupSeconds(), 6, "spin-up kept for next INIT");
        near(kept.agitatorPower(), .1, "agitator power kept for next INIT");
        near(kept.driveScale(), .2, "drive kept for next INIT");
        tap(t, 1, 1); near(kept.launcherVelocity(), 500, "snapshots do not alias");

        t.update(false, false, false, false, true); release(t);
        check(t.isDefault(), "Triangle restores all defaults");
        near(t.launcherVelocity(), 1250, "reset launcher"); near(t.spinupSeconds(), 3, "reset spin-up");
        near(t.driveScale(), 1, "reset drive"); near(t.agitatorPower(), 1, "reset agitator");
        t.update(false, false, false, false, true); t.update(false, false, true, false, true);
        near(t.launcherVelocity(), 1250, "reset dominates and does not repeat");
        release(t);

        tap(t, 1, 2); t.lock(); tap(t, 1, 5); t.update(false, false, false, false, true);
        near(t.launcherVelocity(), 1290, "START locks edits and reset");
        check(t.locked(), "locked flag");

        // PollenBot also exposes drainer adjustments.
        PollenTeleOpTuning drainer = new PollenTeleOpTuning(1250, 3, 1, null, true);
        near(drainer.agitatorFromTrigger(1), .25, "full trigger: slow agitator during intake");
        near(drainer.agitatorFromTrigger(.5), .125, "half trigger: half of that");
        near(drainer.agitatorFromTrigger(-1), -1, "outward keeps full power to clear a jam");
        near(drainer.drainerUpPosition(), .45, "default drainer up");
        near(drainer.drainerDownPosition(), .02, "default drainer down");
        near(drainer.drainerStep(), .01, "default drainer step");
        check(drainer.drainerIsDown(.02000000000001, false), "nudging to DOWN starts draining");
        check(drainer.drainerIsDown(0, false), "nudging past DOWN starts draining");
        check(drainer.drainerIsDown(.10, true), "trimming a deployed drainer keeps collecting");
        check(!drainer.drainerIsDown(.10, false), "partial lowering from UP keeps manual intake");
        check(!drainer.drainerIsDown(.45, true), "nudging back to UP ends draining");
        select(drainer, DRAINER_UP);
        tap(drainer, 1, 1); near(drainer.drainerUpPosition(), .46, "up +0.01");
        tap(drainer, -1, 2); near(drainer.drainerUpPosition(), .44, "up -0.01");
        tap(drainer, 1, 200); near(drainer.drainerUpPosition(), 1, "up capped at servo maximum");
        tap(drainer, -1, 200); near(drainer.drainerUpPosition(), 0, "up capped at servo minimum");
        select(drainer, DRAINER_DOWN);
        tap(drainer, 1, 1); near(drainer.drainerDownPosition(), .03, "down +0.01");
        tap(drainer, -1, 1); near(drainer.drainerDownPosition(), .02, "down -0.01");
        tap(drainer, -1, 200); near(drainer.drainerDownPosition(), 0, "down capped at servo minimum");
        check(!drainer.drainerIsDown(0, false) && drainer.drainerIsDown(0, true),
                "equal presets preserve the toggle state");
        tap(drainer, 1, 200); near(drainer.drainerDownPosition(), 1, "down capped at servo maximum");
        check(drainer.drainerIsDown(1, false) && !drainer.drainerIsDown(0, true),
                "nudge detection follows reversed calibration");
        select(drainer, DRAINER_STEP);
        drainer.update(false, false, false, true, false);
        drainer.update(false, false, false, true, false);
        near(drainer.drainerStep(), .012, "step +0.002, held key does not repeat"); release(drainer);
        tap(drainer, -1, 2); near(drainer.drainerStep(), .008, "step -0.002 retains precision");
        tap(drainer, -1, 1000); near(drainer.drainerStep(), .002, "step stays positive");
        tap(drainer, 1, 1000); near(drainer.drainerStep(), 1, "step capped at servo range");
        check(!drainer.isDefault(), "drainer edits mark settings changed");
        PollenTeleOpTuning savedDrainer = new PollenTeleOpTuning(1250, 3, 1, drainer.snapshot(), true);
        near(savedDrainer.drainerUpPosition(), 0, "up remembered");
        near(savedDrainer.drainerDownPosition(), 1, "down remembered");
        near(savedDrainer.drainerStep(), 1, "step remembered");
        drainer.update(false, true, false, false, false); release(drainer);
        check(drainer.selected() == LAUNCHER, "v39: the PollenBot menu wraps after drainer step");
        drainer.update(false, true, false, false, false); release(drainer);
        check(drainer.selected() == DRIVE, "v39: drive power is the second PollenBot row");
        drainer.update(false, true, false, false, false); release(drainer);
        check(drainer.selected() == INTAKE_AGITATOR, "v76: intake agitator power is the third row");
        select(drainer, PollenTeleOpTuning.Row.AIM_LEFT);
        check(java.util.Arrays.equals(drainer.rows(), new PollenTeleOpTuning.Row[]{LAUNCHER, DRIVE,
                INTAKE_AGITATOR, DRAIN_AGITATOR, DRAIN_REVERSE, PollenTeleOpTuning.Row.AIM_LEFT, CIRCLE_FEED, CIRCLE_BASE, CIRCLE_SLOPE, CIRCLE_DISTANCE,
                LIGHT_NEAR, LIGHT_FAR, SPINUP, AGITATOR, BACKOFF, LAUNCHER_P, LAUNCHER_F, F_COMP,
                DRAINER_UP, DRAINER_DOWN, DRAINER_STEP}),
                "PollenBot rows to check first, Circle and light rows after the aim, launcher experiments, never-changed rows last");
        near(drainer.aimTargetLeftIn(), 2, "aim target defaults to 2 in left (v72)");
        tap(drainer, 1, 1); near(drainer.aimTargetLeftIn(), 2.5, "aim target +0.5 in");
        tap(drainer, -1, 5); near(drainer.aimTargetLeftIn(), 0, "aim target -0.5 in steps, through zero");
        near(new PollenTeleOpTuning(1250, 3, 1, drainer.snapshot(), true).aimTargetLeftIn(), 0, "aim target remembered");
        drainer.update(false, true, false, false, false); release(drainer);
        check(drainer.selected() == CIRCLE_FEED, "v55: Circle feed seconds follows the aim target");
        near(drainer.circleFeedSeconds(), 3, "Circle feeds 3 s by default");
        tap(drainer, -1, 20); near(drainer.circleFeedSeconds(), 0, "Circle feed 0 = aim only");
        check(!drainer.circleShot().enabled(), "feed 0 turns the Circle shot off");
        drainer.update(false, true, false, false, false); release(drainer);
        near(drainer.circleBaseVelocity(), 1040, "Circle base defaults to R1's 1040 (v71)");
        tap(drainer, 1, 100); near(drainer.circleBaseVelocity(), PollenCircleShot.MAX_TPS, "Circle base capped at MAX_TPS");
        drainer.update(false, true, false, false, false); release(drainer);
        near(drainer.circleTicksPerInch(), 8, "Circle slope defaults to 8 ticks/s per inch");
        tap(drainer, -1, 50); near(drainer.circleTicksPerInch(), 0, "Circle slope stops at 0 (fixed speed)");
        drainer.update(false, true, false, false, false); release(drainer);
        near(drainer.circleBaseDistanceIn(), 50, "Circle base distance defaults to 40 in");
        tap(drainer, 1, 3); near(drainer.circleBaseDistanceIn(), 53, "Circle base distance 1 in steps");
        PollenTeleOpTuning circleKept = new PollenTeleOpTuning(1250, 3, 1, drainer.snapshot(), true);
        near(circleKept.circleFeedSeconds(), 0, "Circle feed remembered");
        near(circleKept.circleBaseVelocity(), PollenCircleShot.MAX_TPS, "Circle base remembered");
        near(circleKept.circleTicksPerInch(), 0, "Circle slope remembered");
        near(circleKept.circleBaseDistanceIn(), 53, "Circle distance remembered");
        check(!circleKept.isDefault(), "Circle edits mark settings changed");
        drainer.update(false, true, false, false, false); release(drainer);
        check(drainer.selected() == LIGHT_NEAR, "the light's green range follows the Circle rows");
        near(drainer.lightNearIn(), 38, "light green from 38 in by default");
        near(drainer.lightFarIn(), 52, "light green to 52 in by default");
        tap(drainer, 1, 20); near(drainer.lightNearIn(), 52, "near past far: the range is still low-high");
        near(drainer.lightFarIn(), 58, "near past far: the range is still low-high (far side)");
        tap(drainer, -1, 20);
        drainer.update(false, true, false, false, false); release(drainer);
        check(drainer.selected() == LIGHT_FAR, "light far follows light near");
        tap(drainer, 1, 100); near(drainer.lightFarIn(), 100, "light far capped at 100 in");
        tap(drainer, -1, 48); near(drainer.lightFarIn(), 52, "light far 1 in steps");
        drainer.update(false, true, false, false, false); release(drainer);
        check(drainer.selected() == SPINUP, "spin-up follows the light rows");
        drainer.update(false, false, false, false, true); release(drainer);
        check(drainer.isDefault(), "Triangle also resets drainer settings");
        near(drainer.drainerUpPosition(), .45, "reset up");
        near(drainer.drainerDownPosition(), .02, "reset down");
        near(drainer.drainerStep(), .01, "reset step");
        near(drainer.aimTargetLeftIn(), 2, "reset aim target");
        select(drainer, DRAINER_STEP); drainer.lock(); tap(drainer, 1, 2);
        drainer.update(false, false, false, false, true);
        near(drainer.drainerStep(), .01, "START freezes drainer step and reset");
        near(savedDrainer.drainerStep(), 1, "drainer snapshots do not alias");

        near(PollenTeleOpTuning.triggerPower(1, .25, false), .75, "R2 minus L2");
        near(PollenTeleOpTuning.triggerPower(1, 0, true), 0, "L1 blocks inward trigger");
        near(PollenTeleOpTuning.triggerPower(0, 1, true), -1, "L1 permits outward trigger");
        launcherRows();
        drainRows();

        PollenTeleOpTuning servoOnly = PollenTeleOpTuning.drainerOnly(null);
        check(servoOnly.selected() == DRAINER_UP, "servo-only menu starts on up");
        servoOnly.update(true, false, false, false, false); release(servoOnly);
        check(servoOnly.selected() == DRAINER_STEP, "servo-only UP wraps to step");
        servoOnly.update(false, true, false, false, false); release(servoOnly);
        check(servoOnly.selected() == DRAINER_UP, "servo-only DOWN wraps to up");
        tap(servoOnly, 1, 1); near(servoOnly.drainerUpPosition(), .46, "servo-only up +0.01");
        select(servoOnly, DRAINER_DOWN); tap(servoOnly, 1, 1);
        near(servoOnly.drainerDownPosition(), .03, "servo-only down +0.01");
        select(servoOnly, DRAINER_STEP); tap(servoOnly, 1, 1);
        near(servoOnly.drainerStep(), .012, "servo-only step +0.002");
        select(servoOnly, DRAINER_CLEAR); tap(servoOnly, 1, 1);
        PollenDrainer savedArm = new PollenDrainer();
        check(savedArm.values.load(servoOnly.arm().values.overrides()).isEmpty(), "Load saved arm");
        near(savedArm.clear(), .46 - .43 * .21, "Calibration shot clearance");
        PollenTeleOpTuning driving = PollenTeleOpTuning.drainerOnly(null);
        driving.useArm(savedArm);
        near(driving.arm().clear(), savedArm.clear(), "TeleOp matches calibration");
        select(servoOnly, DRAINER_STEP);
        PollenTeleOpTuning servoRemembered = PollenTeleOpTuning.drainerOnly(servoOnly.snapshot());
        near(servoRemembered.drainerUpPosition(), .46, "servo-only up remembered");
        near(servoRemembered.drainerDownPosition(), .03, "servo-only down remembered");
        near(servoRemembered.drainerStep(), .012, "servo-only step remembered");
        near(servoRemembered.arm().percent(), 21, "servo-only clearance remembered");
        check(servoRemembered.display(DRAINER_CLEAR).contains("CHANGED"), "clearance edit visible");
        check(!servoRemembered.display(LAUNCHER).contains("CHANGED"), "other defaults stay unmarked");
        servoOnly.update(false, false, false, false, true); release(servoOnly);
        check(servoOnly.isDefault(), "servo-only Triangle resets settings");
        servoOnly.lock(); tap(servoOnly, 1, 1);
        near(servoOnly.drainerStep(), .01, "servo-only START locks settings");

        boolean rejected = false;
        try { new PollenTeleOpTuning(1250, -1, 1, null); } catch (IllegalArgumentException expected) { rejected = true; }
        check(rejected, "negative spin-up rejected");
        System.out.println("PollenTeleOpTuningTest: " + checks + " checks passed");
    }

    /** Two drain options, ON by default since v77. Off must be exactly the v73 commands. */
    private static void drainRows() {
        PollenTeleOpTuning t = new PollenTeleOpTuning(1040, 3, 1, null, true);
        check(t.drainAgitator() && t.drainReverse() && t.isDefault(), "drain options on by default");
        select(t, DRAIN_AGITATOR); tap(t, -1, 1); select(t, DRAIN_REVERSE); tap(t, -1, 1);
        check(!t.drainAgitator() && !t.drainReverse() && !t.isDefault(), "LEFT turns each off and marks settings changed");
        double[] triggers = {-1, -.5, -.1, -.05, 0, .05, .5, 1}, speeds = {-300, 0, 299, 300, 1040, Double.NaN}, targets = {-300, 0, 1040};
        boolean[] both = {false, true};
        for (double trigger : triggers) for (boolean down : both) {
            for (boolean feeding : both) {
                double v73 = down ? 1.0 : Math.min(1.0, trigger + (feeding ? .5 : 0));
                near(t.intakePower(trigger, down, feeding, .5), v73, "options off: roller = v73");
            }
            for (boolean l1 : both) for (double target : targets) for (double speed : speeds)
                near(t.agitatorNotFeeding(trigger, down, l1, target, speed), trigger > 0 ? trigger * .25 : trigger, "options off: agitator = v73");
        }
        select(t, DRAIN_AGITATOR); tap(t, 1, 2);
        check(t.drainAgitator() && !t.drainReverse() && !t.isDefault(), "RIGHT turns on only the drain agitator");
        near(t.agitatorNotFeeding(0, true, false, 0, 0), .25, "draining turns the agitator without R2");
        near(t.agitatorNotFeeding(.5, true, false, 0, 0), .25, "a half R2 does not slow it");
        near(t.agitatorNotFeeding(0, false, false, 0, 0), 0, "drainer up: needs R2 as before");
        near(t.agitatorNotFeeding(0, true, true, 0, 0), 0, "L1 blocks it");
        near(t.agitatorNotFeeding(0, true, false, 1040, 0), 0, "spinning up blocks it");
        near(t.agitatorNotFeeding(0, true, false, 0, 600), 0, "a coasting flywheel blocks it");
        near(t.agitatorNotFeeding(0, true, false, 0, Double.NaN), 0, "a bad speed reading blocks it");
        near(t.agitatorNotFeeding(-1, true, false, 0, 0), -1, "L2 still pushes out");
        near(t.intakePower(-1, true, false, .5), 1, "the roller option is separate");
        select(t, DRAIN_REVERSE); tap(t, 1, 1);
        near(t.intakePower(-1, true, false, .5), -1, "L2 reverses the roller while draining");
        near(t.intakePower(-.05, true, false, .5), 1, "a brushed L2 keeps draining");
        near(t.intakePower(0, true, false, .5), 1, "no L2: full power in");
        near(t.intakePower(-1, true, true, .5), 1, "feeding: as before");
        near(t.intakePower(-1, false, false, .5), -1, "drainer up: as before");
        PollenTeleOpTuning kept = new PollenTeleOpTuning(1040, 3, 1, t.snapshot(), true);
        check(kept.drainAgitator() && kept.drainReverse(), "drain options remembered");
        tap(t, -1, 1); check(!t.drainReverse() && t.drainAgitator(), "LEFT turns it off");
        check(!new PollenTeleOpTuning(1040, 3, 1, t.snapshot(), true).drainReverse(), "OFF is remembered too");
        t.update(false, false, false, false, true); release(t);
        check(t.isDefault() && t.drainAgitator() && t.drainReverse(), "Triangle turns the drain options back on");
    }

    /** Back-off, launcher P and F, battery correction: same rows in Calibration Launcher and TeleOp. */
    private static void launcherRows() {
        PollenTeleOpTuning l = new PollenTeleOpTuning(1160, 3, 1, null);
        check(java.util.Arrays.equals(l.rows(), new PollenTeleOpTuning.Row[]{LAUNCHER, SPINUP, AGITATOR, BACKOFF,
                LAUNCHER_P, LAUNCHER_F, F_COMP, INTAKE_AGITATOR}), "Calibration Launcher menu has the PIDF and back-off rows");
        select(l, INTAKE_AGITATOR); tap(l, 1, 1);
        check(!l.isDefault(), "Practice intake edit must be visible");
        near(l.agitatorFromTrigger(1), .30, "Practice uses the driving trigger rule");
        tap(l, -1, 1);
        near(l.backOffSeconds(), 0, "back-off off by default");
        check(!l.backOff().enabled(), "back-off 0 s = disabled");
        near(l.launcherP(), PollenLauncherPidf.P, "P defaults to the shared gain");
        near(l.launcherF(), PollenLauncherPidf.F, "F defaults to the shared gain");
        check(!l.fBatteryComp() && !l.launcherPidf().compensating(), "battery correction off by default");
        near(PollenLauncherPidf.P, 150, "shared P (v70)");
        near(PollenLauncherPidf.F, 14.5, "shared F (v70)");
        select(l, BACKOFF); tap(l, 1, 3); near(l.backOffSeconds(), .15, "back-off 0.05 s steps");
        tap(l, 1, 100); near(l.backOffSeconds(), PollenAgitatorBackOff.MAX_SECONDS, "back-off capped");
        check(!l.isDefault(), "back-off marks settings changed");
        select(l, LAUNCHER_P); tap(l, 1, 2); near(l.launcherP(), PollenLauncherPidf.P + 10, "P +5 per tap");
        tap(l, -1, 100); near(l.launcherP(), 0, "P floor 0");
        select(l, LAUNCHER_F); tap(l, 1, 3); near(l.launcherF(), PollenLauncherPidf.F + 1.5, "F +0.5 per tap");
        select(l, F_COMP); tap(l, 1, 1); check(l.fBatteryComp(), "RIGHT turns battery correction on");
        tap(l, 1, 1); check(l.fBatteryComp(), "RIGHT again stays on");
        PollenTeleOpTuning kept = new PollenTeleOpTuning(1160, 3, 1, l.snapshot());
        check(kept.fBatteryComp() && kept.launcherF() == PollenLauncherPidf.F + 1.5 && kept.launcherP() == 0
                && kept.backOffSeconds() == PollenAgitatorBackOff.MAX_SECONDS, "launcher rows remembered");
        tap(l, -1, 1); check(!l.fBatteryComp(), "LEFT turns it off");
        l.update(false, false, false, false, true); release(l);
        check(l.isDefault() && l.launcherP() == PollenLauncherPidf.P && l.launcherF() == PollenLauncherPidf.F && l.backOffSeconds() == 0,
                "Triangle resets the launcher rows");
    }
}
