package org.firstinspires.ftc.teamcode.pollen;

import java.io.*;
import java.util.Properties;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

/** Saved CHANGES (never full copies) on the Control Hub, in FIRST/pollen-hive (normally
 * /sdcard/FIRST/pollen-hive): camera.properties (all hive modes), primary.properties,
 * secondary.properties. The run recordings live in its subfolders (PollenRunLog lists them).
 * Pull the folder to promote changes to code defaults:
 *   adb pull /sdcard/FIRST/pollen-hive ~/Desktop/pollen-hive
 *   python3 tools/hive-promote-defaults.py ~/Desktop/pollen-hive */
public final class PollenHiveStore {
    private PollenHiveStore() { }
    public static final String CAMERA = "camera", PRIMARY = "primary", SECONDARY = "secondary", ALLIANCE = "alliance";
    public static File folder() { return new File(AppUtil.FIRST_FOLDER, "pollen-hive"); }
    private static File file(String name) { return new File(folder(), name + ".properties"); }

    /** When this app was last installed on the Hub, by the Hub's clock ("2026-11-15T21:40:12").
     * Written at START so two installs that share a BUILD label can be told apart in the logs. */
    public static String installed() {
        try {
            android.content.Context context = AppUtil.getDefContext();
            long millis = context.getPackageManager().getPackageInfo(context.getPackageName(), 0).lastUpdateTime;
            return new java.text.SimpleDateFormat("yyyy-MM-dd'T'HH:mm:ss", java.util.Locale.US).format(new java.util.Date(millis));
        } catch (Exception ex) { return "unknown"; }
    }

    /** One line for INIT screens and START logs: free space and how full each log folder is.
     * Reads the folders, so call it once in init(), not every loop. */
    public static PollenRunLog.Storage storage() { return PollenRunLog.storage(folder()); }

    /** One compact text report per run, alongside the saved settings. */
    public static File newReport(String kind) throws IOException {
        File dir = new File(folder(), "reports");
        if (!dir.isDirectory() && !dir.mkdirs()) throw new IOException("Cannot create " + dir);
        File report = File.createTempFile(kind + "-" + System.currentTimeMillis() + "-", ".txt", dir);
        appendReport(report, 0, "build=" + PollenConfig.BUILD + " run=" + kind);
        return report;
    }
    public static void appendReport(File report, double seconds, String text) throws IOException {
        try (Writer out = new OutputStreamWriter(new FileOutputStream(report, true), "UTF-8")) {
            out.write(String.format(java.util.Locale.US, "%.3fs %s%n", seconds, text));
        }
    }

    /** Remember the alliance an auto chose (1 RED, 2 BLUE) for TeleOp Circle; newest write wins. */
    public static void saveAlliance(int side, String source) throws IOException {
        java.util.Properties p = PollenAlliance.toProperties(side, System.currentTimeMillis(), source);
        File dir = folder();
        if (!dir.isDirectory() && !dir.mkdirs()) throw new IOException("Cannot create " + dir);
        File dest = file(ALLIANCE), temp = new File(dest.getPath() + ".tmp");
        try (FileOutputStream out = new FileOutputStream(temp)) {
            p.store(out, "Pollen alliance chosen in autonomous; TeleOp Circle aims at its hive cells");
            out.getFD().sync();
        }
        if (!temp.renameTo(dest)) throw new IOException("Cannot replace " + dest);
    }
    /** The last alliance an auto chose, or null if none was saved (or the file is unreadable). */
    public static PollenAlliance.Saved loadAlliance() {
        File f = file(ALLIANCE);
        if (!f.isFile()) return null;
        Properties p = new Properties();
        try (InputStream in = new FileInputStream(f)) { p.load(in); }
        catch (IOException ex) { return null; }
        return PollenAlliance.parse(p);
    }

    /** Defaults plus saved changes. Returns a message for telemetry. */
    public static String load(String name, PollenHiveSettings.Values values) {
        File f = file(name);
        if (!f.isFile()) return "no saved changes";
        Properties p = new Properties();
        try (InputStream in = new FileInputStream(f)) { p.load(in); }
        catch (IOException ex) { return "COULD NOT READ " + f + ": " + ex.getMessage(); }
        String header = "";
        try (BufferedReader in = new BufferedReader(new InputStreamReader(new FileInputStream(f), "UTF-8"))) { header = in.readLine(); }
        catch (IOException ex) { /* no header: keep every saved row */ }
        String old = PollenHiveSettings.dropOldLauncherSpeed(p, header);
        String skipped = values.load(p);
        return "saved changes loaded" + (skipped.isEmpty() ? "" : "; IGNORED unknown/invalid: " + skipped)
                + (old.isEmpty() ? "" : "; " + old);
    }

    /** A mode with no saved file of its own yet starts from another mode's saved changes, without its
     * collection rows. Square then saves this mode's own file. */
    public static String load(String name, String base, PollenHiveSettings.Values values) {
        if (file(name).isFile() || !file(base).isFile()) return load(name, values);
        Properties p = new Properties();
        try (InputStream in = new FileInputStream(file(base))) { p.load(in); }
        catch (IOException ex) { return "COULD NOT READ " + file(base) + ": " + ex.getMessage(); }
        String header = "";
        try (BufferedReader in = new BufferedReader(new InputStreamReader(new FileInputStream(file(base)), "UTF-8"))) { header = in.readLine(); }
        catch (IOException ex) { /* no header: keep every saved row */ }
        String old = PollenHiveSettings.dropOldLauncherSpeed(p, header);
        PollenHiveSettings.dropCollection(p);
        String skipped = values.load(p);
        return "saved changes of " + base + " loaded, without its pickup rows" + (skipped.isEmpty() ? "" : "; IGNORED unknown/invalid: " + skipped)
                + (old.isEmpty() ? "" : "; " + old);
    }

    /** Write only the rows that differ from their defaults (an empty file = all defaults). */
    public static void save(String name, PollenHiveSettings.Values values) throws IOException {
        File dir = folder();
        if (!dir.isDirectory() && !dir.mkdirs()) throw new IOException("Cannot create " + dir);
        File dest = file(name), temp = new File(dest.getPath() + ".tmp");
        try (FileOutputStream out = new FileOutputStream(temp)) {
            values.overrides().store(out, "Pollen hive " + name + ": changes from the code defaults, build " + PollenConfig.BUILD);
            out.getFD().sync();
        }
        if (!temp.renameTo(dest)) throw new IOException("Cannot replace " + dest);
        values.markSaved();
    }
}
