package org.firstinspires.ftc.teamcode.pollen;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.RobotLog;

/** Hold the drainer up during driving and shooting autos. The dedicated flower practice
 * takes control of the servo itself so it can lower it with the intake running. */
public final class PollenDrainerHold {
    private PollenDrainerHold() { }

    public static final String SERVO_NAME = "pollenDrainer";

    public static PollenDrainer load() {
        PollenDrainer arm = new PollenDrainer();
        String status = PollenHiveStore.load(PollenDrainer.PROFILE, arm.values);
        if (arm.up() == arm.down() || status.contains("IGNORED")) {
            status += " invalid profile, using defaults";
            arm.values.resetAll();
        }
        RobotLog.ii("PollenDrainer", "%s %s", status, arm);
        return arm;
    }

    /** @return a short status for telemetry/logs; never throws. */
    public static String holdUp(HardwareMap hardwareMap, double up) {
        String status;
        try {
            Servo drainer = hardwareMap.get(Servo.class, SERVO_NAME);
            drainer.setPosition(up);
            status = "held UP at " + up;
        } catch (RuntimeException ex) {
            status = "not held (" + ex.getMessage() + ")";
        }
        RobotLog.ii("PollenDrainer", "Auto drainer %s", status);
        return status;
    }
}
