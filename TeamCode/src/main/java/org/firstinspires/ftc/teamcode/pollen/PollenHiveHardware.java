package org.firstinspires.ftc.teamcode.pollen;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/** Motor setup, commands and diagnostics shared by driver and autonomous modes. */
public final class PollenHiveHardware {
    private PollenHiveHardware() { }

    /** Keep stopping the other motors if one device has disconnected. */
    public static void stopMotors(DcMotor... motors) {
        for (DcMotor motor : motors) {
            if (motor == null) continue;
            try { motor.setPower(0); } catch (RuntimeException ignored) { }
        }
    }

    /** Shared setup for driving, calibration and both match plans. */
    public static DcMotor wheel(HardwareMap map, int index) {
        return powerMotor(map, PollenConfig.DRIVE_NAMES[index], PollenConfig.DRIVE_REVERSED[index]);
    }

    public static DcMotor intake(HardwareMap map) {
        return powerMotor(map, PollenConfig.INTAKE, false);
    }

    public static DcMotor agitator(HardwareMap map) {
        return powerMotor(map, PollenConfig.AGITATOR, true);
    }

    private static DcMotor powerMotor(HardwareMap map, String name, boolean reversed) {
        DcMotor motor = map.get(DcMotor.class, name);
        motor.setPower(0);
        motor.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        return motor;
    }

    /** The launcher uses encoder speed. Each mode sends any INIT edits at START. */
    public static DcMotorEx launcher(HardwareMap map) {
        DcMotorEx motor = map.get(DcMotorEx.class, PollenConfig.LAUNCHER);
        motor.setPower(0);
        motor.setDirection(DcMotorSimple.Direction.REVERSE);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        try {
            sendGains(motor, PollenLauncherPidf.P, PollenLauncherPidf.F);
        } catch (RuntimeException ex) {
            RobotLog.ee("PollenLauncher", "Keeping controller gains: " + ex);
        }
        return motor;
    }

    public static void sendGains(DcMotorEx motor, double p, double f) {
        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(p, PollenLauncherPidf.I, PollenLauncherPidf.D, f));
    }

    static void requireDistinct(String[] names, DcMotor[] motors) {
        for (int i=0;i<motors.length;i++) for (int j=0;j<i;j++) {
            DcMotor a=motors[i], b=motors[j];
            if (a==b || (a.getController()==b.getController() && a.getPortNumber()==b.getPortNumber()))
                throw new IllegalStateException("Motor port shared: "+names[j]+" and "+names[i]);
        }
    }
    static String identity(String name, DcMotor m) {
        if(m==null) return name+"=UNMAPPED";
        try { return name+" controller="+m.getController().getConnectionInfo()+" port="+m.getPortNumber()
                +" connection="+m.getConnectionInfo()+" direction="+m.getDirection()+" mode="+m.getMode()
                +" zero="+m.getZeroPowerBehavior()+" type="+m.getMotorType().getName(); }
        catch(RuntimeException ex) { return name+" identity error="+ex; }
    }
    // SDK power is a controller readback, not an independent electrical measurement.
    static String sample(DcMotor m) {
        if(m==null) return "unmapped";
        try { return "sdk_power="+m.getPower()+" encoder="+m.getCurrentPosition()
                +" velocity="+(m instanceof DcMotorEx?((DcMotorEx)m).getVelocity():Double.NaN); }
        catch(RuntimeException ex) { return "sample_error="+ex; }
    }
    public static double velocity(DcMotorEx m) {
        try { return m.getVelocity(); } catch(RuntimeException ex) { return Double.NaN; }
    }
    public static double launcherCurrent(DcMotorEx m) {
        try { return m.getCurrent(CurrentUnit.AMPS); } catch(RuntimeException ex) { return Double.NaN; }
    }

    /** v68: run the launcher at a speed, or (brake below 0) backwards at that power to stop the wheel. */
    public static void driveLauncher(DcMotorEx launcher, double ticksPerSecond, double brake) {
        boolean plainPower = launcher.getMode() == DcMotor.RunMode.RUN_WITHOUT_ENCODER;
        if (brake < 0) {
            if (!plainPower) launcher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            launcher.setPower(brake);
        } else {
            if (plainPower) { launcher.setPower(0); launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER); }
            launcher.setVelocity(ticksPerSecond);
        }
    }
}
