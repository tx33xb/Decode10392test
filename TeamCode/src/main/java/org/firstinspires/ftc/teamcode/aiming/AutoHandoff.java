package org.firstinspires.ftc.teamcode.aiming;

import org.firstinspires.ftc.teamcode.vision.Cell;

/**
 * Where the auto left the robot and its turret, for the TeleOp that follows it in a match (between the two the robot
 * can't be touched). The auto saves every loop and when it stops; the TeleOp takes it once at INIT. Kept in static
 * fields, which last until the Robot Controller app restarts.
 */
public final class AutoHandoff {

    /** Ignored when older than this (s) at TeleOp INIT: then it's from an earlier run, not this match's auto. */
    public static double MAX_AGE_S = 60.0;

    /** What the auto saved. Field pose like {@link FieldAim} (in, deg); turret angle like {@link Turret} (deg). */
    public static final class Saved {
        public final Cell.Alliance alliance;
        public final double x, y, headingDeg, turretDeg;
        public final long savedAtMs;

        Saved(Cell.Alliance alliance, double x, double y, double headingDeg, double turretDeg, long savedAtMs) {
            this.alliance = alliance;
            this.x = x;
            this.y = y;
            this.headingDeg = headingDeg;
            this.turretDeg = turretDeg;
            this.savedAtMs = savedAtMs;
        }

        public double ageS() {
            return (System.currentTimeMillis() - savedAtMs) / 1000.0;
        }
    }

    private static Saved saved;

    private AutoHandoff() {}

    /** Auto: the robot is at this field pose (heading in radians) with the turret at this angle (deg). */
    public static void save(Cell.Alliance alliance, double x, double y, double headingRad, double turretDeg) {
        saved = new Saved(alliance, x, y, Math.toDegrees(headingRad), turretDeg, System.currentTimeMillis());
    }

    /**
     * TeleOp INIT: what the auto saved, if it's recent and for this alliance; otherwise null. Either way it's used up,
     * so a later TeleOp run can't pick up a stale one.
     */
    public static Saved take(Cell.Alliance alliance) {
        Saved s = saved;
        saved = null;
        if (s == null || s.alliance != alliance || s.ageS() > MAX_AGE_S) return null;
        return s;
    }
}
