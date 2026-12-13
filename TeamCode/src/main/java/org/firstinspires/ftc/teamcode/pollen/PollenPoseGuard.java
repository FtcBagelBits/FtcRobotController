package org.firstinspires.ftc.teamcode.pollen;

/**
 * Keeps one continuous position for a hive auto (v62). Pure Java.
 *
 *  - The first good reading after START becomes (0, 0, 0). On 2026-12-11 the secondary refused to
 *    run because the robot had been moved after INIT. It is placed against the wall before START,
 *    so START is the right moment to call zero.
 *  - If readings stop (the auto stands still meanwhile) and come back somewhere else, the Pinpoint
 *    restarted and lost its place. The robot has hardly moved, so carry on from the last position.
 *    The estimate can then be a few inches off: good enough to park, and the log says so.
 */
public final class PollenPoseGuard {
    /** After a gap, a jump bigger than this is a restarted Pinpoint, not the robot coasting. */
    static final double JUMP_IN = 8, JUMP_DEG = 40;
    private double[] last;                      // the position given out, or null before the first one
    private double fromX, fromY, fromH, toX, toY, toH; // raw reading "from" means position "to"
    private boolean ready;
    private int reanchors;

    /** raw is {x, y, heading} from the Pinpoint (inches, radians), or null if it could not be read. */
    public double[] update(double[] raw, boolean statusReady) {
        boolean good = statusReady && raw != null && Double.isFinite(raw[0]) && Double.isFinite(raw[1]) && Double.isFinite(raw[2]);
        if (!good) { ready = false; return position(); }
        if (last == null) anchor(raw, new double[3]);
        double[] p = convert(raw);
        if (!ready && last != null && (Math.hypot(p[0] - last[0], p[1] - last[1]) > JUMP_IN
                || Math.abs(Math.toDegrees(PollenOdometryDrive.wrap(p[2] - last[2]))) > JUMP_DEG)) {
            anchor(raw, last); p = convert(raw); reanchors++;
        }
        ready = true; last = p;
        return position();
    }
    private void anchor(double[] raw, double[] position) {
        fromX = raw[0]; fromY = raw[1]; fromH = raw[2];
        toX = position[0]; toY = position[1]; toH = position[2];
    }
    private double[] convert(double[] raw) {
        double turn = PollenOdometryDrive.wrap(toH - fromH), c = Math.cos(turn), s = Math.sin(turn);
        double dx = raw[0] - fromX, dy = raw[1] - fromY;
        return new double[]{toX + c * dx - s * dy, toY + s * dx + c * dy, PollenOdometryDrive.wrap(raw[2] + turn)};
    }
    /** A good reading has arrived, so there is a zero. */
    public boolean started() { return last != null; }
    /** The last update was good. */
    public boolean ready() { return ready; }
    public int reanchors() { return reanchors; }
    private double[] position() { return last == null ? new double[3] : last.clone(); }
}
