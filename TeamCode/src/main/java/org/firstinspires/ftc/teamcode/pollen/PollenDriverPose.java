package org.firstinspires.ftc.teamcode.pollen;

/** Driver control continues during a Pinpoint outage. Never aim using a stale position. */
public final class PollenDriverPose {
    private static final double RETRY_SECONDS = .25;
    public double x = Double.NaN, y = Double.NaN, heading = Double.NaN, turnRate;
    public String status = "NO PINPOINT";
    public final PollenHiveAnchor hive = new PollenHiveAnchor();
    private double retryAt, lastAt;
    private boolean missing;

    public boolean shouldRead(double now) { return now >= retryAt; }

    /** Return an event only on loss or recovery, so a missing pod cannot flood the log. */
    public String update(double now, String deviceStatus, double rawX, double rawY, double rawHeading) {
        if (!"READY".equals(deviceStatus)) return unavailable(now, deviceStatus);
        if (!Double.isFinite(rawX) || !Double.isFinite(rawY) || !Double.isFinite(rawHeading))
            return unavailable(now, "INVALID POSE");

        double[] route = PollenFacing.routePose(rawX, rawY, rawHeading);
        turnRate = Double.isFinite(heading) && now > lastAt
                ? PollenOdometryDrive.wrap(route[2] - heading) / (now - lastAt) : 0;
        x = route[0];
        y = route[1];
        heading = route[2];
        lastAt = now;
        status = deviceStatus;
        boolean recovered = missing;
        missing = false;
        return recovered ? "PINPOINT back" : null;
    }

    public String unavailable(double now, String reason) {
        x = y = heading = Double.NaN;
        turnRate = 0;
        retryAt = now + RETRY_SECONDS;
        status = reason;
        if (missing) return null;
        missing = true;
        // A restart can change the coordinate origin while the driver is moving.
        hive.forget();
        return "PINPOINT lost " + reason;
    }
}
