package org.firstinspires.ftc.teamcode.pollen;

import java.util.Locale;
import java.util.Properties;

/** Shared auto and camera INIT menus. Per-route geometry lives in PollenHiveRoute.
 *
 * How the team iterates:
 *  1. Defaults here should be right: place the robot, pick the auto, INIT, START.
 *  2. To try something, change a row in the INIT menu. Rows that differ from their default are
 *     marked CHANGED. Square saves the changed rows on the Control Hub (FIRST/pollen-hive/*.properties)
 *     so they stay until reset. Only differences are saved, never a full copy.
 *  3. When a change is proven, make it the new default: pull the folder and run
 *     tools/hive-promote-defaults.py, which rewrites the numbers in the row() lines below. Commit,
 *     install: the row is no longer CHANGED.
 *
 * Each row: key (file name of the setting; the promote tool finds it), label, default for PRIMARY,
 * default for SECONDARY, step for one D-pad press, min, max. CAMERA rows use the same default for both.
 * Route distances are cm from START, forward = toward the hive, left = left looking at the hive;
 * derivations are in docs/POLLEN_HIVE_TESTING.md (CAD, docs/POLLEN_FIELD_LAYOUT.md).
 */
public final class PollenHiveSettings {
    private PollenHiveSettings() { }

    public static final class Row {
        public final String key, label;
        public final double primary, secondary, step, min, max;
        Row(String key, String label, double primary, double secondary, double step, double min, double max) {
            this.key = key; this.label = label; this.primary = primary; this.secondary = secondary;
            this.step = step; this.min = min; this.max = max;
        }
    }
    private static Row row(String key, String label, double primary, double secondary, double step, double min, double max) {
        return new Row(key, label, primary, secondary, step, min, max);
    }

    /** Old logs include execution=2 (live). Never load or save another value. */
    public static final String NOT_SAVED = "execution";

    /** Settings shared by the two roles. The file key stays stable if the menu moves. */
    public static final Row[] ROUTE = {
        row("execution", "Execution", 2, 2, 1, 0, 2),
        row("side", "Calibration side", 0, 0, 1, 0, 2),
        row("startDelay", "Start delay s", 0, 0, 0.5, 0, 20),
        row("firstFeed", "First feed s", 4, 4, 0.5, 0, 20),
        row("firstWindow", "First shot window s", 5, 5, 0.5, 0, 20),
        row("launcher", "Launcher ticks/s", 1020, 1060, 20, 500, 2500),
        row("turnPower", "Turn power", 0.4, 0.4, 0.05, 0.1, 0.8),
        row("feedAgitator", "Feed agitator power", 1, 1, 0.05, 0, 1),
        row("park", "Park", 1, 1, 1, 0, 1),
        row("park2Forward", "Park2 forward cm", 10, 20.32, 1, -350, 350),
        row("park2Left", "Park2 left cm", 63.5, 0, 1, -350, 350),
        row("park3Forward", "Park3 forward cm", 222.4659, 37.0459, 1, -350, 350),
        row("park3Left", "Park3 left cm", 109.8762319108, -116.76634, 1, -350, 350),
        row("matchTravelPower", "Match travel and park power", 1, 1, .05, .1, 1),
        row("matchFirstFeed", "first agitator feed s", 3, 3, .5, 0, 20),
        row("matchSecondFeed", "second agitator feed s", 3, 3, .5, 0, 20),
        row("matchFlowerShakes", "flower left-right cycles", 2, 2, 1, 0, 8),
        row("matchFlowerCleanup", "flower forward-back cycles", 2, 2, 1, 0, 8),
        row("clearOut", "Clear-out s after volley", 3, 3, .5, 0, 6),
        row("feedPausePct", "Pause feed below launcher %", 0, 0, 1, 0, 95),
        row("parkActiveAt", "Park by (working) s", 29, 29, .5, 20, 30),
        row("parkIdleAt", "Park by (idle) s", 27, 27, .5, 20, 30),
        row("matchParkSeconds", "Park drive estimate s", 4.1, 2, .1, .5, 20),
    };

    /** Launcher speed control, the same rows as PollenBot's INIT (v70). PollenHiveRoute adds them at the
     * end of every mode's values, so no older index moves. */
    public static final Row[] LAUNCHER_GAINS = {
        row("launcherP", "Launcher P", PollenLauncherPidf.P, PollenLauncherPidf.P, PollenTeleOpTuning.P_STEP, 0, PollenTeleOpTuning.MAX_P),
        row("launcherF", "Launcher F", PollenLauncherPidf.F, PollenLauncherPidf.F, PollenTeleOpTuning.F_STEP, 0, PollenTeleOpTuning.MAX_F),
    };

    private static final double EXTRA = IsHiveReadyForShot.AUTO_UP_EXTRA_HIGH_IN;
    private static final int MISSES = IsHiveReadyForShot.AUTO_FORGIVE_FRAMES;

    /** Camera rows, shared by all hive modes (one saved file). See IsHiveReadyForShot. */
    public static final Row[] CAMERA = {
        row("pipeline", "Limelight pipeline", 4, 4, 1, 0, 9),
        // v57: 15.5 (was 11.75). The Limelight was moved up 2026-12-09, same tilt; floor to lens
        // center about 15.5 in. Tag heights stay correct because tilt is unchanged; camera distance
        // (Circle speed, light) does not use this row. Recheck with Calibration Hive Camera.
        row("lensHeight", "Lens height in", 15.5, 15.5, 0.25, 2, 30),
        row("tilt", "Camera tilt up deg", 31.6, 31.6, 0.1, -10, 80),
        // v38: 0 (was 2.62, fitted when the camera was turned right). The camera was straightened;
        // six 2026-11-19 shot-pose traces imply -0.6 +- 1 in (robot placement scatter about 3 in),
        // Calibration Hive Aim at the start +0.2 in. Fine-tune with Calibration Hive Aim's readout.
        row("sideways", "Camera sideways correction in", 0, 0, 0.25, -12, 12),
        row("upHeight", "UP tag height in", 50.7, 50.7, 0.1, 30, 70),
        row("downHeight", "DOWN tag height in", 35.6, 35.6, 0.1, 20, 50),
        row("band", "UP/DOWN band +/- in", 3.0, 3.0, 0.25, 0.5, 6),
        row("oursMaxSideways", "Our cell max sideways in", 12.5, 12.5, 0.5, 2, 30),
        // Retest with zero extra tolerance after calibrating a new mount.
        row("extraHighIn", "Auto UP extra height in", EXTRA, EXTRA, .5, 0, EXTRA),
        row("forgivenFrames", "Auto ignored outliers", MISSES, MISSES, 1, 0, MISSES),
    };

    /** Current values for one table (auto rows for primary or secondary, or the camera rows). */
    public static final class Values {
        public final Row[] rows;
        public final boolean secondary;
        public final double[] v;
        private final double[] saved;
        public Values(Row[] rows, boolean secondary) {
            this.rows = rows; this.secondary = secondary; v = new double[rows.length]; saved = new double[rows.length];
            resetAll(); System.arraycopy(v, 0, saved, 0, v.length);
        }
        public double def(int i) { return secondary ? rows[i].secondary : rows[i].primary; }
        public boolean changed(int i) { return !same(v[i], def(i)); }
        /** Edited in this INIT but not saved yet (Execution never counts: it is never saved). */
        public boolean unsaved(int i) { return !NOT_SAVED.equals(rows[i].key) && !same(v[i], saved[i]); }
        public int changedCount() { int n = 0; for (int i = 0; i < v.length; i++) if (changed(i)) n++; return n; }
        public int unsavedCount() { int n = 0; for (int i = 0; i < v.length; i++) if (unsaved(i)) n++; return n; }
        public void reset(int i) { v[i] = def(i); }
        public void resetAll() { for (int i = 0; i < v.length; i++) reset(i); }
        /** Route reset must not change this run's motor policy. */
        public void resetExceptExecution() {
            for (int i = 0; i < v.length; i++) if (!NOT_SAVED.equals(rows[i].key)) reset(i);
        }
        public void edit(int i, int delta) {
            Row r = rows[i];
            double x = Double.isNaN(v[i]) ? (r.key.equals("tilt") ? 40 : r.min) : v[i] + delta * r.step;
            x = Math.round(x * 1e6) / 1e6; // no 0.30000000000000004
            v[i] = Math.max(r.min, Math.min(r.max, x));
        }
        private boolean has(String key) {
            for (Row row : rows) if (row.key.equals(key)) return true;
            return false;
        }
        public int index(String key) {
            for (int i = 0; i < rows.length; i++) if (rows[i].key.equals(key)) return i;
            throw new IllegalArgumentException("No setting " + key);
        }
        public void set(String key, double value) { v[index(key)] = value; }
        public double get(String key) { return v[index(key)]; }
        /** The rows that differ from their defaults, for the Hub file. */
        public Properties overrides() {
            Properties p = new Properties();
            for (int i = 0; i < v.length; i++)
                if (changed(i) && !NOT_SAVED.equals(rows[i].key)) p.setProperty(rows[i].key, Double.toString(v[i]));
            return p;
        }
        /** Apply saved overrides on top of the defaults. Unknown keys and bad numbers are reported, not used. */
        public String load(Properties p) {
            StringBuilder skipped = new StringBuilder();
            for (String key : p.stringPropertyNames()) {
                if (key.startsWith("#") || NOT_SAVED.equals(key) || key.equals("build")) continue;
                try {
                    // Old profiles specified seconds left instead of the arrival time.
                    String target = key;
                    if (key.equals("parkMargin") && has("parkActiveAt")) target = "parkActiveAt";
                    boolean convert = !target.equals(key);
                    if (convert && p.containsKey(target)) continue;
                    int i = index(target);
                    double x = Double.parseDouble(p.getProperty(key).trim());
                    if (convert) x = 30 - x;
                    if ((Double.isNaN(x) && !key.equals("tilt")) || (!Double.isNaN(x) && (x < rows[i].min || x > rows[i].max))) throw new IllegalArgumentException("out of range");
                    v[i] = x;
                } catch (RuntimeException ex) { skipped.append(skipped.length() == 0 ? "" : ", ").append(key); }
            }
            System.arraycopy(v, 0, saved, 0, v.length);
            return skipped.toString();
        }
        public void markSaved() { System.arraycopy(v, 0, saved, 0, v.length); }
        public String text(int i) { return format(rows[i].key, v[i]); }
        /** e.g. "Launcher ticks/s: 1200   ** CHANGED (default 1180) **" */
        public String line(int i) {
            String s = rows[i].label + ": " + text(i);
            if (changed(i)) s += "   ** CHANGED (default " + format(rows[i].key, def(i)) + ")"
                    + (NOT_SAVED.equals(rows[i].key) ? ", this run only" : unsaved(i) ? ", NOT SAVED" : "") + " **";
            else if (unsaved(i)) s += "   (back to default, Square to save)";
            return s;
        }
        /** "Side=RED, Launcher ticks/s=1200" or "" */
        public String changedSummary() {
            StringBuilder b = new StringBuilder();
            for (int i = 0; i < v.length; i++)
                if (changed(i)) b.append(b.length() == 0 ? "" : ", ").append(rows[i].label).append('=').append(text(i));
            return b.toString();
        }
    }

    /** The launcher gains changed in this build: a speed saved before it would now shoot too fast. */
    static final int LAUNCHER_GAINS_BUILD = 70;
    /** v62: a launcher speed saved for the OLD flywheel (1140 from v48 was still overriding 1060 on
     * 2026-12-11) is not used. header is the file's first line, which names the build that saved it.
     * Returns a note for the INIT screen, or "". Saving again with Square keeps any new value. */
    static String dropOldLauncherSpeed(Properties p, String header) {
        java.util.regex.Matcher m = java.util.regex.Pattern.compile("build pollen-hive-v(\\d+)").matcher(header == null ? "" : header);
        if (!p.containsKey("launcher") || !m.find() || m.group(1).length() > 9 || Integer.parseInt(m.group(1)) >= LAUNCHER_GAINS_BUILD) return "";
        return "launcher speed " + p.remove("launcher") + " saved by v" + m.group(1) + " is for the old launcher settings: NOT USED";
    }

    /** Rows that say where and how a mode picks up; they mean something else in a mode with another pickup. */
    static void dropCollection(Properties p) {
        for (String key : p.stringPropertyNames())
            if (key.startsWith("collection") || key.startsWith("matchGarden") || key.startsWith("matchFlower")) p.remove(key);
    }

    public static boolean same(double a, double b) { return Double.isNaN(a) ? Double.isNaN(b) : Math.abs(a - b) < 1e-9; }

    public static String format(String key, double x) {
        if (key.equals("execution")) return x == 0 ? "DRY (no motors)" : x == 1 ? "DRIVE (drivetrain only)" : "LIVE";
        if (key.equals("side")) return x == 1 ? "RED" : x == 2 ? "BLUE" : "AUTO (detect)";
        if (key.equals("park")) return x == 0 ? "no" : "yes";
        if (key.equals(PollenHiveRoute.PARK_INTAKE)) return x == 0 ? "OFF" : "ON";
        if (Double.isNaN(x)) return "NOT SET";
        if (x == Math.rint(x) && Math.abs(x) < 1e6) return String.format(Locale.US, "%.0f", x);
        return String.format(Locale.US, "%.2f", x);
    }
}
