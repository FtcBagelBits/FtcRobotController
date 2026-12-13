package org.firstinspires.ftc.teamcode.pollen;

import java.io.File;

/** Calibration CSVs share the existing trace budget. A full folder must never stop the robot. */
public final class PollenCalibrationLog {
    private PollenHiveTrace trace;
    private String error = "not started";

    public void start(String kind, Object... columns) {
        try {
            File folder = new File(PollenHiveStore.folder(), "traces");
            trace = new PollenHiveTrace(folder, kind + "-" + System.currentTimeMillis());
            trace.row(0, true, columns);
        } catch (Exception ex) {
            error = "NOT RECORDING: " + ex.getMessage();
        }
    }

    public void sample(double seconds, Object... fields) {
        if (trace != null) trace.row(seconds, false, fields);
    }

    public String status() {
        if (trace == null) return error;
        return trace.fileName + " " + trace.status;
    }

    public void close() {
        if (trace != null) trace.close();
    }
}
