package org.firstinspires.ftc.teamcode.pollen;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.RobotLog;

/** PollenTurretHold against the SDK stand-ins: holds a Servo named "turret" at the forward
 * position with the WIDE pulse range, and a robot without one keeps running. */
public final class PollenTurretHoldTest {
    private static int checks;
    private static void check(boolean ok, String what) {
        if (!ok) throw new AssertionError(what);
        checks++;
    }

    /** A servo with PWM control, like the Control Hub's servo ports. */
    static final class FakeServo implements Servo, PwmControl {
        double position = Double.NaN; PwmRange range; int commands;
        @Override public void setPosition(double p) { position = p; commands++; }
        @Override public double getPosition() { return position; }
        @Override public void setPwmRange(PwmRange r) { range = r; }
        @Override public PwmRange getPwmRange() { return range; }
    }
    /** A servo without PWM control (an expansion servo controller, say). */
    static class PlainServo implements Servo {
        double position = Double.NaN;
        @Override public void setPosition(double p) { position = p; }
        @Override public double getPosition() { return position; }
    }

    public static void main(String[] args) {
        // No turret configured: not held, and nothing throws.
        String none = PollenTurretHold.holdForward(new HardwareMap());
        check(none.startsWith("not held"), "no turret: " + none);
        check(PollenTurretHold.logValue(none).equals("not_held"), "no turret log value");

        // Turret on a Control Hub servo port.
        HardwareMap map = new HardwareMap();
        FakeServo turret = new FakeServo();
        map.put(PollenConfig.TURRET_NAME, turret);
        String held = PollenTurretHold.holdForward(map);
        check(turret.position == PollenConfig.TURRET_FORWARD_POSITION && turret.commands == 1, "forward position commanded once");
        check(turret.range != null && turret.range.usPulseLower == PollenConfig.TURRET_PWM_LOW_US
                && turret.range.usPulseUpper == PollenConfig.TURRET_PWM_HIGH_US, "WIDE pulse range set");
        check(held.startsWith("held FORWARD at") && held.contains("WIDE"), "status: " + held);
        check(PollenTurretHold.logValue(held).startsWith("held_"), "held log value");
        check(RobotLog.LINES.get(RobotLog.LINES.size() - 1).contains("PollenTurret"), "robot log line written");

        // A servo without PWM control still gets the position; range reported as STANDARD.
        HardwareMap plainMap = new HardwareMap();
        PlainServo plain = new PlainServo();
        plainMap.put(PollenConfig.TURRET_NAME, plain);
        String plainStatus = PollenTurretHold.holdForward(plainMap);
        check(plain.position == PollenConfig.TURRET_FORWARD_POSITION && plainStatus.contains("STANDARD"), "plain servo: " + plainStatus);

        // A servo that throws (disconnected, say) must not stop the OpMode.
        HardwareMap badMap = new HardwareMap();
        badMap.put(PollenConfig.TURRET_NAME, new PlainServo() {
            @Override public void setPosition(double p) { throw new IllegalStateException("module offline"); }
        });
        String bad = PollenTurretHold.holdForward(badMap);
        check(bad.startsWith("not held") && bad.contains("module offline"), "throwing servo: " + bad);

        System.out.println("PollenTurretHoldTest: " + checks + " checks passed");
    }
}
