package com.qualcomm.robotcore.hardware;

import java.util.LinkedHashMap;
import java.util.Map;

/** STAND-IN for the FTC SDK class. tryGet and put(String, HardwareDevice) have the real
 * signatures; the no-argument constructor exists only here (the real one needs an Android Context). */
public class HardwareMap {
    private final Map<String, HardwareDevice> devices = new LinkedHashMap<>();

    public void put(String deviceName, HardwareDevice device) { devices.put(deviceName, device); }

    public <T> T tryGet(Class<? extends T> classOrInterface, String deviceName) {
        HardwareDevice device = devices.get(deviceName);
        return classOrInterface.isInstance(device) ? classOrInterface.cast(device) : null;
    }

    public <T> T get(Class<? extends T> classOrInterface, String deviceName) {
        T result = tryGet(classOrInterface, deviceName);
        if (result == null) throw new IllegalArgumentException("Unable to find a hardware device with name \"" + deviceName + "\"");
        return result;
    }
}
