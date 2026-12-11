package org.firstinspires.ftc.teamcode.pollen;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.RobotLog;

import java.util.Locale;

/** v58: hold the turret at its fixed forward position (PollenConfig.TURRET_FORWARD_POSITION).
 *
 * The turret does not yet turn reliably all the way, so no match mode aims with it: it stays
 * pointed straight out of the robot's front, and Circle turns the whole robot (PollenHiveAim), as it
 * did before the turret. The autos hold it from INIT (the camera on top of it must face the hive for
 * the INIT hive check and the alliance detection); PollenBot TeleOp and Calibration Launcher hold it
 * at START. The servo keeps the position until the OpMode stops.
 *
 * Optional hardware: a robot without a Servo named "turret" runs as before, and the screen and the
 * robot log say "not held". Calibration Turret (test/TurretTest) is the only mode that moves it. */
public final class PollenTurretHold {
    private PollenTurretHold() { }

    /** Look up the turret servo and command the forward position. Never throws.
     * @return a short status for telemetry and the logs. */
    public static String holdForward(HardwareMap hardwareMap) {
        String status;
        try {
            Servo turret = hardwareMap.tryGet(Servo.class, PollenConfig.TURRET_NAME);
            if (turret == null) status = "not held (no Servo named " + PollenConfig.TURRET_NAME + ")";
            else {
                String range = "STANDARD";
                if (turret instanceof PwmControl) {
                    ((PwmControl) turret).setPwmRange(new PwmControl.PwmRange(
                            PollenConfig.TURRET_PWM_LOW_US, PollenConfig.TURRET_PWM_HIGH_US));
                    range = String.format(Locale.US, "WIDE %.0f-%.0f us", PollenConfig.TURRET_PWM_LOW_US, PollenConfig.TURRET_PWM_HIGH_US);
                }
                turret.setPosition(PollenConfig.TURRET_FORWARD_POSITION);
                status = String.format(Locale.US, "held FORWARD at %.3f (%s)", PollenConfig.TURRET_FORWARD_POSITION, range);
            }
        } catch (RuntimeException ex) {
            status = "not held (" + ex.getMessage() + ")";
        }
        RobotLog.ii("PollenTurret", "Turret %s", status);
        return status;
    }

    /** One word for the logs: turret=held|none. */
    public static String logValue(String status) {
        return status != null && status.startsWith("held") ? "held_" + String.format(Locale.US, "%.3f", PollenConfig.TURRET_FORWARD_POSITION) : "not_held";
    }
}
