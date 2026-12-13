package com.qualcomm.robotcore.util;

import java.util.ArrayList;
import java.util.List;

/** STAND-IN for the FTC SDK class: ii/ee with the real signatures; lines are kept for tests. */
public class RobotLog {
    public static final List<String> LINES = new ArrayList<>();
    public static void ii(String tag, String format, Object... args) { LINES.add("I " + tag + ": " + String.format(format, args)); }
    public static void ii(String tag, String message) { LINES.add("I " + tag + ": " + message); }
    public static void ee(String tag, String format, Object... args) { LINES.add("E " + tag + ": " + String.format(format, args)); }
    public static void ee(String tag, String message) { LINES.add("E " + tag + ": " + message); }
}
