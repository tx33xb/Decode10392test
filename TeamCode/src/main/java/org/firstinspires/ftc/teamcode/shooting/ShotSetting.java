package org.firstinspires.ftc.teamcode.shooting;

/**
 * One measured shot: at this distance, these shooter settings scored. Immutable.
 * The units of {@code velocity} are whatever the shooter controller takes (RPM, ticks/s, or power).
 */
public final class ShotSetting {

    /** Horizontal distance from the aim origin to the target (inches), as shown by the targeting test. */
    public final double distanceIn;
    public final double velocity;
    /** Launch angle (degrees), or NaN if the shooter has no adjustable angle. */
    public final double launchAngleDeg;
    /** Any other mechanism settings (e.g. hood servo position), in a fixed order you choose. May be empty. */
    private final double[] extras;

    public ShotSetting(double distanceIn, double velocity) {
        this(distanceIn, velocity, Double.NaN);
    }

    public ShotSetting(double distanceIn, double velocity, double launchAngleDeg, double... extras) {
        this.distanceIn = distanceIn;
        this.velocity = velocity;
        this.launchAngleDeg = launchAngleDeg;
        this.extras = extras == null ? new double[0] : extras.clone();
    }

    public boolean hasLaunchAngle() {
        return !Double.isNaN(launchAngleDeg);
    }

    public int extraCount() {
        return extras.length;
    }

    public double extra(int i) {
        return extras[i];
    }

    /** Straight-line blend toward {@code o}; t = 0 gives this, t = 1 gives o. */
    ShotSetting lerp(ShotSetting o, double t) {
        int n = Math.min(extras.length, o.extras.length);
        double[] e = new double[n];
        for (int i = 0; i < n; i++) e[i] = extras[i] + (o.extras[i] - extras[i]) * t;
        double angle = hasLaunchAngle() && o.hasLaunchAngle()
                ? launchAngleDeg + (o.launchAngleDeg - launchAngleDeg) * t : Double.NaN;
        return new ShotSetting(distanceIn + (o.distanceIn - distanceIn) * t,
                velocity + (o.velocity - velocity) * t, angle, e);
    }

    @Override
    public String toString() {
        StringBuilder sb = new StringBuilder(String.format("%.1f in: vel %.1f", distanceIn, velocity));
        if (hasLaunchAngle()) sb.append(String.format(", angle %.1f°", launchAngleDeg));
        for (double v : extras) sb.append(String.format(", %.3f", v));
        return sb.toString();
    }
}
