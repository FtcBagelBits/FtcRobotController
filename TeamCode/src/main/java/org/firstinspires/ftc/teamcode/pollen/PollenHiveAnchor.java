package org.firstinspires.ftc.teamcode.pollen;

import java.util.HashMap;
import java.util.Locale;
import java.util.Map;

/**
 * Where our hive cells are in the Pinpoint's own coordinates, learned from the Limelight (v55).
 *
 * In a match TeleOp the Pinpoint is zeroed wherever the robot stood at INIT, so it does not know
 * where the hive is. But every time the camera sees one of our cells, the robot's pose plus the
 * camera's bearing and distance say where that cell is in those same coordinates. This class keeps
 * that point (smoothed over many frames). When Circle is pressed and the camera cannot see the
 * cell (a ball in the way, glare, facing the wrong way), the odometry alone gives the distance and
 * the heading to turn to. The Pinpoint drifts only a little in a 2-minute match.
 *
 * Coordinates: route directions (PollenFacing): x forward = toward the hive from the start, y left,
 * heading radians counterclockwise; the launcher end is the route's "front". The launcher (and the
 * Limelight over it) is LAUNCHER_LEFT_OF_CENTER_INCHES left of the robot's center and
 * PollenConfig.LAUNCHER_FORWARD_OF_CENTER_IN toward the launcher end. Pure Java.
 */
public final class PollenHiveAnchor {
    /** Frames are used only while the robot turns slower than this (camera delay smears fast turns). */
    public static final double MAX_TURN_DEG_S = 30;
    /** ... and drives slower than this, inches per second. */
    public static final double MAX_SPEED_IN_S = 20;
    /** Each new frame moves the stored point this much of the way to what the frame says. */
    public static final double GAIN = .3;

    /** Where a cell is, and the odometry answer for the robot's current pose. */
    public static final class Fix {
        public final int cell, sightings;
        /** Launcher-to-cell distance along the launcher's line, inches (comparable to the camera's). */
        public final double distanceIn;
        /** Route heading (radians) that points the launcher's line at the cell. */
        public final double headingRad;
        public final double ageS;
        Fix(int cell, int sightings, double distanceIn, double headingRad, double ageS) {
            this.cell = cell; this.sightings = sightings; this.distanceIn = distanceIn; this.headingRad = headingRad; this.ageS = ageS;
        }
        public String describe() {
            return String.format(Locale.US, "cell %d, %.0f in, aim %.1f deg, seen %d times, last %.0f s ago",
                    cell, distanceIn, Math.toDegrees(headingRad), sightings, ageS);
        }
    }

    private static final class Spot { double x, y, seenAt; int sightings; }
    private final Map<Integer, Spot> spots = new HashMap<>();
    private double lastX = Double.NaN, lastY = Double.NaN, lastAt = Double.NaN;

    /** The launcher's (and camera's) position for a robot center at (x, y), heading h. */
    public static double[] launcher(double x, double y, double h) {
        double f = PollenConfig.LAUNCHER_FORWARD_OF_CENTER_IN, l = PollenFieldGeometry.LAUNCHER_LEFT_OF_CENTER_INCHES;
        return new double[] {x + f * Math.cos(h) - l * Math.sin(h), y + f * Math.sin(h) + l * Math.cos(h)};
    }

    /** Every loop. b = this loop's FRESH camera bearing to one of our cells, or null. turnRate in
     * radians per second. Returns true when the frame updated a cell's point. */
    public boolean see(double now, double x, double y, double h, double turnRate, PollenHiveAim.Bearing b) {
        boolean poseOk = Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(h);
        double speed = poseOk && Double.isFinite(lastX) && now > lastAt ? Math.hypot(x - lastX, y - lastY) / (now - lastAt) : 0;
        if (poseOk) { lastX = x; lastY = y; lastAt = now; }
        if (!poseOk || b == null || !Double.isFinite(b.distanceIn) || !Double.isFinite(b.degrees)) return false;
        if (Double.isFinite(turnRate) && Math.abs(Math.toDegrees(turnRate)) > MAX_TURN_DEG_S) return false;
        if (speed > MAX_SPEED_IN_S) return false;
        double[] cam = launcher(x, y, h);
        double dir = h - Math.toRadians(b.degrees); // + bearing = to the right = clockwise
        double tx = cam[0] + b.distanceIn * Math.cos(dir), ty = cam[1] + b.distanceIn * Math.sin(dir);
        Spot s = spots.get(b.cluster);
        if (s == null) { s = new Spot(); s.x = tx; s.y = ty; spots.put(b.cluster, s); }
        else { s.x += GAIN * (tx - s.x); s.y += GAIN * (ty - s.y); }
        s.sightings++; s.seenAt = now;
        return true;
    }

    /** The nearest cell seen so far, from a robot at (x, y), or null (never seen, or no pose). */
    public Fix fix(double now, double x, double y) {
        if (!Double.isFinite(x) || !Double.isFinite(y)) return null;
        Fix best = null;
        for (Map.Entry<Integer, Spot> e : spots.entrySet()) {
            Spot s = e.getValue();
            double dx = s.x - x, dy = s.y - y, r = Math.hypot(dx, dy);
            double l = PollenFieldGeometry.LAUNCHER_LEFT_OF_CENTER_INCHES;
            if (r <= Math.abs(l) + 1) continue; // on top of it: no sensible aim
            // Turning about the center moves the launcher: the heading puts the launcher's LINE
            // (l to the left of the center, parallel to the heading) through the cell.
            double along = Math.sqrt(r * r - l * l);
            double heading = Math.atan2(dy, dx) - Math.asin(l / r);
            Fix f = new Fix(e.getKey(), s.sightings, along - PollenConfig.LAUNCHER_FORWARD_OF_CENTER_IN, heading, now - s.seenAt);
            if (best == null || f.distanceIn < best.distanceIn) best = f;
        }
        return best;
    }

    /** A new Pinpoint coordinate system needs a new camera sighting. */
    public void forget() {
        spots.clear();
        lastX = lastY = lastAt = Double.NaN;
    }

    public boolean known() { return !spots.isEmpty(); }
}
