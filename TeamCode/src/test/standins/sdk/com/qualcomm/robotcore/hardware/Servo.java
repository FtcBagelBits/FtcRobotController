package com.qualcomm.robotcore.hardware;

/** STAND-IN for the FTC SDK interface: only the methods robot code here calls. */
public interface Servo extends HardwareDevice {
    void setPosition(double position);
    double getPosition();
}
