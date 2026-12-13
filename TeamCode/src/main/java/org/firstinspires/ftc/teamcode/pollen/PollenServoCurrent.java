package org.firstinspires.ftc.teamcode.pollen;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.lynx.commands.core.LynxGetADCCommand;
import com.qualcomm.hardware.lynx.commands.core.LynxGetServoEnableCommand;
import com.qualcomm.hardware.lynx.commands.core.LynxGetServoPulseWidthCommand;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.Locale;

/** v64: total current into the Control Hub's servo ports, in milliamps. */
public final class PollenServoCurrent {
    private LynxModule hub;

    public PollenServoCurrent(HardwareMap hardwareMap) {
        try { for (LynxModule m : hardwareMap.getAll(LynxModule.class)) if (m.isParent()) hub = m; }
        catch (RuntimeException ignored) { }
    }
    /** v66: what the HUB says it is sending on a servo port, not what we asked for. Three messages to
     * the hub: for the calibration mode, not for a match. Never throws. */
    public String readback(int port) {
        if (hub == null) return "no Control Hub found";
        try {
            boolean on = new LynxGetServoEnableCommand(hub, port).sendReceive().isEnabled();
            int pulse = new LynxGetServoPulseWidthCommand(hub, port).sendReceive().getPulseWidth();
            int fiveVolts = new LynxGetADCCommand(hub, LynxGetADCCommand.Channel.FIVE_VOLT_MONITOR, LynxGetADCCommand.Mode.ENGINEERING).sendReceive().getValue();
            return String.format(Locale.US, "port %d output %s, pulse %d us, hub 5V rail %.2f V", port, on ? "ON" : "OFF", pulse, fiveVolts / 1000.0);
        } catch (InterruptedException ex) { Thread.currentThread().interrupt(); return "interrupted"; }
        catch (Exception ex) { return "could not read port " + port + ": " + ex; }
    }
    /** NaN when it cannot be read. Never throws. One message to the hub, so do not call it every loop. */
    public double milliamps() {
        if (hub == null) return Double.NaN;
        try {
            return new LynxGetADCCommand(hub, LynxGetADCCommand.Channel.SERVO_CURRENT, LynxGetADCCommand.Mode.ENGINEERING).sendReceive().getValue();
        } catch (InterruptedException ex) { Thread.currentThread().interrupt(); return Double.NaN; }
        catch (Exception ex) { return Double.NaN; }
    }
}
