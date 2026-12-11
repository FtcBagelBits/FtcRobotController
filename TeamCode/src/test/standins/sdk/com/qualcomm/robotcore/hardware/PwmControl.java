package com.qualcomm.robotcore.hardware;

/** STAND-IN for the FTC SDK interface: same names and signatures for what robot code here uses. */
public interface PwmControl {
    void setPwmRange(PwmRange range);
    PwmRange getPwmRange();

    class PwmRange {
        public static final double usFrameDefault = 20000;
        public final double usPulseLower, usPulseUpper, usFrame;
        public PwmRange(double usPulseLower, double usPulseUpper) { this(usPulseLower, usPulseUpper, usFrameDefault); }
        public PwmRange(double usPulseLower, double usPulseUpper, double usFrame) {
            this.usPulseLower = usPulseLower; this.usPulseUpper = usPulseUpper; this.usFrame = usFrame;
        }
    }
}
