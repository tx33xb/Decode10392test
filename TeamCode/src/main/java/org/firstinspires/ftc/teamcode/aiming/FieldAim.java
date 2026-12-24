package org.firstinspires.ftc.teamcode.aiming;

import org.firstinspires.ftc.teamcode.vision.CameraMount;
import org.firstinspires.ftc.teamcode.vision.Cell;
import org.firstinspires.ftc.teamcode.vision.HiveTag;
import org.firstinspires.ftc.teamcode.vision.TagObservation;
import org.firstinspires.ftc.teamcode.vision.Vec3;

import java.util.ArrayDeque;
import java.util.List;
import java.util.Locale;

/**
 * Field-position aiming, like last season's TeleOp: the robot's field pose comes from odometry, each CELL opening
 * is a fixed point on the field, and the turret angle is worked out from the two. The field is split in half: on
 * the audience half the turret aims at the alliance's AUDIENCE CELL, on the far half at its FAR CELL (each CELL's
 * opening faces its own half of the field).
 *
 * The aim points are where a CELL's opening is while that CELL is UP (its HIVE tipped toward it). Shoot only at an
 * up CELL; nothing here can tell which CELL is up.
 *
 * Field frame (Pedro style, inches): seen from the audience, origin at the front-left corner (red alliance wall /
 * audience wall), +x to the right (toward blue), +y away from the audience, heading 0 = +x, counter-clockwise +.
 *
 * Odometry always drives the aim (every loop, also with no tags in view). The Limelight only helps
 * ({@link #correct}): when it sees the aimed-at CELL's tags, the direction it sees them in is compared with the
 * direction odometry says the CELL is in, and the aim point is moved a share of the difference toward what the
 * camera sees. That correction stays when the tags leave the picture, so it fixes a start pose that was a little off,
 * odometry drift and small errors in the CELL positions alike. It uses only the tags' image angles (tx / ty), not the
 * Limelight's 3D tag poses. Heading always comes from the Pinpoint.
 */
public class FieldAim {

    // ---------- Field (competition manual section 9, TU06) ----------

    /**
     * Opening centers of the UP CELLS (x, y, height above the tiles), worked out from manual figures 9-8 to 9-11:
     * HIVE structure in the field center, red HIVE left of it and blue right (red alliance on the left seen from the
     * audience), HIVES 25.5 in apart, pivots 43.95 in up, CELL tipped 30° up, opening 53.5–65.6 in above the tiles.
     * Opening center 16.5 in out from the pivot toward its side of the field, 58.4 in up.
     * Check on a real field and correct here if the shots are consistently off to one side.
     */
    public static Vec3 RED_AUDIENCE_AIM  = new Vec3(59.25, 55.5, 58.4);
    public static Vec3 RED_FAR_AIM       = new Vec3(59.25, 88.5, 58.4);
    public static Vec3 BLUE_AUDIENCE_AIM = new Vec3(84.75, 55.5, 58.4);
    public static Vec3 BLUE_FAR_AIM      = new Vec3(84.75, 88.5, 58.4);

    /** Field y of the split between the audience half and the far half. */
    public static double SPLIT_Y = 72.0;
    /** The aimed-at CELL only switches once the robot is this far (in) past the split, so it can't flicker. */
    public static double SPLIT_HYSTERESIS_IN = 4.0;

    // ---------- Pose ----------

    /**
     * Corner poses for RED (robot center, in; heading deg): in a corner, back against the red wall, facing blue
     * (away from the red drivers). BLUE is mirrored (x = 144 - x, heading 180 - heading). Used by the corner reset
     * ({@link #resetToNearestCorner}).
     */
    public static double START_X = 9.0, START_AUDIENCE_Y = 9.0, START_FAR_Y = 135.0, START_HEADING_DEG = 0.0;

    // ---------- Limelight correction ----------

    /** Share of the seen aim error removed per picture. Larger = locks on faster, but more jitter. */
    public static double CORRECTION_GAIN = 0.15;
    /** A picture whose direction disagrees with odometry by more than this (deg) is ignored as a bad read. */
    public static double MAX_BEARING_ERROR_DEG = 35.0;
    /** The correction never moves the aim point further than this (in) from the CELL position above. */
    public static double MAX_OFFSET_IN = 36.0;
    /** Pictures taken while moving faster than this are skipped: the time match gets less exact. */
    public static double CORRECT_MAX_TURN_DEG_S = 150.0;
    public static double CORRECT_MAX_TURRET_DEG_S = 150.0;
    /** Odometry history kept to match each picture to the moment it was taken (ms). */
    public static long HISTORY_MS = 1000;

    private final Cell.Alliance alliance;

    // field pose = origin + rotate(originHeading) * odometry pose (odometry = Pinpoint, zeroed at INIT)
    private double originX, originY, originHeading;
    private double x, y, heading; // current field pose (in, rad)
    private double offsetX, offsetY; // Limelight correction of the aim point (field, in)

    private Cell cell;            // CELL being aimed at
    private double turretDeg, distanceIn;

    /** Odometry + turret angle at one moment. */
    private static final class Sample {
        final long ms;
        final double x, y, heading, turret;

        Sample(long ms, double x, double y, double heading, double turret) {
            this.ms = ms;
            this.x = x;
            this.y = y;
            this.heading = heading;
            this.turret = turret;
        }
    }

    private final ArrayDeque<Sample> history = new ArrayDeque<>();
    private long lastCaptureMs = Long.MIN_VALUE;
    private int accepted = 0, rejected = 0;
    private String lastNote = "no tags yet";

    public FieldAim(Cell.Alliance alliance) {
        this.alliance = alliance;
        resetTo(Cell.Side.AUDIENCE, 0, 0, 0);
    }

    /** Start corner field pose {x, y, heading deg} for an alliance (RED as set above, BLUE mirrored). */
    public static double[] startPose(Cell.Alliance alliance, Cell.Side corner) {
        double y = corner == Cell.Side.AUDIENCE ? START_AUDIENCE_Y : START_FAR_Y;
        return alliance == Cell.Alliance.RED ? new double[]{START_X, y, START_HEADING_DEG}
                : new double[]{144.0 - START_X, y, 180.0 - START_HEADING_DEG};
    }

    /**
     * The robot sits at this field pose (in, deg), e.g. where the auto left it. Pass the current odometry pose. Also
     * clears the Limelight correction. The corner reset still works afterward.
     */
    public void setStartPose(double fieldX, double fieldY, double headingDeg,
                             double odoX, double odoY, double odoHeading) {
        placeAt(fieldX, fieldY, headingDeg, odoX, odoY, odoHeading);
    }

    /**
     * Call every loop with the odometry pose (Pinpoint: x forward, y left at its reset, in; heading rad, CCW +) and
     * the turret angle (rad), stamped with System.currentTimeMillis() (the clock Limelight frame times use).
     */
    public void update(long nowMs, double odoX, double odoY, double odoHeading, double turretRad) {
        history.addLast(new Sample(nowMs, odoX, odoY, odoHeading, turretRad));
        while (history.size() > 2 && history.getFirst().ms < nowMs - HISTORY_MS) history.removeFirst();
        update(odoX, odoY, odoHeading);
    }

    private void update(double odoX, double odoY, double odoHeading) {
        double[] f = toField(odoX, odoY, odoHeading);
        x = f[0];
        y = f[1];
        heading = f[2];

        if (cell.side == Cell.Side.AUDIENCE && y > SPLIT_Y + SPLIT_HYSTERESIS_IN) cell = cellFor(Cell.Side.FAR);
        else if (cell.side == Cell.Side.FAR && y < SPLIT_Y - SPLIT_HYSTERESIS_IN) cell = cellFor(Cell.Side.AUDIENCE);

        // Aim point in the robot frame (x forward, y left), then from the turret's axis.
        double[] a = correctedAim();
        double dx = a[0] - x, dy = a[1] - y;
        double ch = Math.cos(heading), sh = Math.sin(heading);
        double fx = dx * ch + dy * sh - CameraMount.TURRET_PIVOT_FORWARD_IN;
        double fy = -dx * sh + dy * ch - CameraMount.TURRET_PIVOT_LEFT_IN;
        turretDeg = Math.toDegrees(Math.atan2(fy, fx));
        distanceIn = Math.hypot(fx, fy);
    }

    /** Odometry pose to field pose {x, y, heading}. */
    private double[] toField(double odoX, double odoY, double odoHeading) {
        double c = Math.cos(originHeading), s = Math.sin(originHeading);
        return new double[]{originX + odoX * c - odoY * s, originY + odoX * s + odoY * c, originHeading + odoHeading};
    }

    /** Aimed-at CELL's opening with the Limelight correction, field {x, y}. */
    private double[] correctedAim() {
        Vec3 a = aimPoint(cell);
        return new double[]{a.x + offsetX, a.y + offsetY};
    }

    /**
     * Use the field pose as the odometry pose (no offset), for code that already tracks the field pose itself, like a
     * Pedro auto: then pass the follower's pose to {@link #update}.
     */
    public void useFieldPoseAsOdometry() {
        originX = originY = originHeading = 0.0;
    }

    /**
     * Corner reset, to clear drift: the robot sits squarely in one of its alliance's two corners (back against the
     * alliance wall, side against the end wall, facing the other alliance). The corner is the closer one by the
     * current field pose (audience half or far half), so drift up to ~60 in still picks the right one. Pass the
     * current odometry pose. Clears the Limelight correction too. Returns the corner used.
     */
    public Cell.Side resetToNearestCorner(double odoX, double odoY, double odoHeading) {
        Cell.Side corner = y < SPLIT_Y ? Cell.Side.AUDIENCE : Cell.Side.FAR;
        resetTo(corner, odoX, odoY, odoHeading);
        return corner;
    }

    private void resetTo(Cell.Side corner, double odoX, double odoY, double odoHeading) {
        double[] p = startPose(alliance, corner);
        placeAt(p[0], p[1], p[2], odoX, odoY, odoHeading);
    }

    private void placeAt(double fieldX, double fieldY, double headingDeg,
                         double odoX, double odoY, double odoHeading) {
        setPose(fieldX, fieldY, Math.toRadians(headingDeg), odoX, odoY, odoHeading);
        cell = cellFor(fieldY < SPLIT_Y ? Cell.Side.AUDIENCE : Cell.Side.FAR);
        offsetX = offsetY = 0.0;
        update(odoX, odoY, odoHeading);
    }

    /**
     * Limelight help. Pass the tags of the latest picture ({@code LimelightVision.getTags()}) every loop; each picture
     * is used once. Only the aimed-at CELL's tags count. Their mean direction (from tx / ty, the camera's tilt and
     * where the camera sat when the picture was taken) is compared with the direction odometry gives for the CELL;
     * the aim point moves {@link #CORRECTION_GAIN} of the way toward the seen direction, at the same distance.
     */
    public void correct(List<TagObservation> tags) {
        if (tags.isEmpty()) return;
        long captureMs = tags.get(0).captureMs;
        if (captureMs == lastCaptureMs) return; // same picture as last loop
        lastCaptureMs = captureMs;

        double sumSin = 0, sumCos = 0;
        int n = 0;
        for (TagObservation t : tags) {
            HiveTag tag = HiveTag.fromId(t.id);
            if (tag == null || tag.cell != cell) continue;
            double b = bearingFromImage(t.txDeg, t.tyDeg);
            sumSin += Math.sin(b);
            sumCos += Math.cos(b);
            n++;
        }
        if (n == 0) {
            lastNote = "no " + cell + " tags in view";
            return;
        }
        if (!CameraMount.MEASURED) {
            lastNote = "camera mount not measured, not used";
            return;
        }
        Sample then = sampleAt(captureMs);
        if (then == null) {
            lastNote = "picture older than history";
            return;
        }
        double[] motion = motionAt(captureMs);
        if (motion[1] > CORRECT_MAX_TURN_DEG_S || motion[2] > CORRECT_MAX_TURRET_DEG_S) {
            lastNote = "turning too fast, skipped";
            return;
        }

        // Camera on the field when the picture was taken: it swings with the turret around the turret's axis.
        double[] pose = toField(then.x, then.y, then.heading);
        double turretH = pose[2] + then.turret;
        double pivotX = pose[0] + CameraMount.TURRET_PIVOT_FORWARD_IN * Math.cos(pose[2])
                - CameraMount.TURRET_PIVOT_LEFT_IN * Math.sin(pose[2]);
        double pivotY = pose[1] + CameraMount.TURRET_PIVOT_FORWARD_IN * Math.sin(pose[2])
                + CameraMount.TURRET_PIVOT_LEFT_IN * Math.cos(pose[2]);
        double camF = CameraMount.FORWARD_IN - CameraMount.TURRET_PIVOT_FORWARD_IN;
        double camL = CameraMount.LEFT_IN - CameraMount.TURRET_PIVOT_LEFT_IN;
        double camX = pivotX + camF * Math.cos(turretH) - camL * Math.sin(turretH);
        double camY = pivotY + camF * Math.sin(turretH) + camL * Math.cos(turretH);

        double[] a = correctedAim();
        double seenDir = turretH + Math.toRadians(CameraMount.YAW_LEFT_DEG) + Math.atan2(sumSin, sumCos);
        double expectedDir = Math.atan2(a[1] - camY, a[0] - camX);
        double errorDeg = Math.toDegrees(wrap(seenDir - expectedDir));
        if (Math.abs(errorDeg) > MAX_BEARING_ERROR_DEG) {
            rejected++;
            lastNote = String.format(Locale.US, "%s seen %.0f° off, ignored as a bad read", cell, errorDeg);
            return;
        }

        // Where the CELL would be along the seen direction, at the distance odometry gives; move toward it.
        double d = Math.hypot(a[0] - camX, a[1] - camY);
        double seenX = camX + d * Math.cos(seenDir), seenY = camY + d * Math.sin(seenDir);
        offsetX += CORRECTION_GAIN * (seenX - a[0]);
        offsetY += CORRECTION_GAIN * (seenY - a[1]);
        double len = Math.hypot(offsetX, offsetY);
        if (len > MAX_OFFSET_IN) {
            offsetX *= MAX_OFFSET_IN / len;
            offsetY *= MAX_OFFSET_IN / len;
        }
        accepted++;
        lastNote = String.format(Locale.US, "%s %d tags, %+.1f° off", cell, n, errorDeg);

        Sample now = history.getLast();
        update(now.x, now.y, now.heading);
    }

    /**
     * Horizontal direction (rad, + = left of the camera's heading) of a point the Limelight sees at tx / ty (deg,
     * tx + = right, ty + = up), allowing for the camera's upward tilt: with the camera pitched up, tx alone isn't the
     * horizontal angle.
     */
    public static double bearingFromImage(double txDeg, double tyDeg) {
        double p = Math.toRadians(CameraMount.PITCH_UP_DEG);
        double forward = Math.cos(p) - Math.tan(Math.toRadians(tyDeg)) * Math.sin(p);
        return Math.atan2(-Math.tan(Math.toRadians(txDeg)), forward);
    }

    /** Turret angle (rad) at a wall-clock ms, from history; for {@code TargetTracker.setTurretAngleSource}. */
    public double turretAngleAt(long ms) {
        Sample sample = sampleAt(ms);
        if (sample != null) return sample.turret;
        return history.isEmpty() ? 0.0 : history.getLast().turret;
    }

    /** Odometry interpolated to a wall-clock ms, or null if outside the history. */
    private Sample sampleAt(long ms) {
        Sample prev = null;
        for (Sample s : history) {
            if (s.ms >= ms) {
                if (prev == null) return s.ms == ms ? s : null;
                double f = s.ms == prev.ms ? 0.0 : (ms - prev.ms) / (double) (s.ms - prev.ms);
                return new Sample(ms, lerp(prev.x, s.x, f), lerp(prev.y, s.y, f),
                        prev.heading + wrap(s.heading - prev.heading) * f, lerp(prev.turret, s.turret, f));
            }
            prev = s;
        }
        // Newer than the last sample (clocks a few ms apart): use the latest.
        return prev != null && ms - prev.ms < 50 ? prev : null;
    }

    /** {speed in/s, turn deg/s, turret deg/s} over ~100 ms around ms. */
    private double[] motionAt(long ms) {
        Sample a = null, b = null;
        for (Sample s : history) {
            if (s.ms <= ms - 50) a = s;
            if (b == null && s.ms >= ms + 50) b = s;
        }
        if (a == null) a = history.getFirst();
        if (b == null) b = history.getLast();
        double dt = (b.ms - a.ms) / 1000.0;
        if (dt <= 0) return new double[]{0, 0, 0};
        return new double[]{
                Math.hypot(b.x - a.x, b.y - a.y) / dt,
                Math.toDegrees(Math.abs(wrap(b.heading - a.heading))) / dt,
                Math.toDegrees(Math.abs(b.turret - a.turret)) / dt};
    }

    private static double lerp(double a, double b, double f) {
        return a + (b - a) * f;
    }

    private static double wrap(double rad) {
        return Math.atan2(Math.sin(rad), Math.cos(rad));
    }

    /** Sets the origin so the given odometry pose maps to the given field pose. */
    private void setPose(double fieldX, double fieldY, double fieldHeading,
                         double odoX, double odoY, double odoHeading) {
        originHeading = fieldHeading - odoHeading;
        double c = Math.cos(originHeading), s = Math.sin(originHeading);
        originX = fieldX - (odoX * c - odoY * s);
        originY = fieldY - (odoX * s + odoY * c);
    }

    private Cell cellFor(Cell.Side side) {
        for (Cell c : Cell.values()) if (c.alliance == alliance && c.side == side) return c;
        throw new IllegalStateException();
    }

    public static Vec3 aimPoint(Cell cell) {
        switch (cell) {
            case RED_AUDIENCE:  return RED_AUDIENCE_AIM;
            case RED_FAR:       return RED_FAR_AIM;
            case BLUE_AUDIENCE: return BLUE_AUDIENCE_AIM;
            default:            return BLUE_FAR_AIM;
        }
    }

    /** CELL being aimed at (by field half). */
    public Cell getCell() { return cell; }
    /** Turret angle that faces the CELL (deg, robot frame, 0 = forward, + = left). */
    public double getTurretDeg() { return turretDeg; }
    /** Horizontal distance from the turret axis to the CELL opening (in), e.g. for shooter speed. */
    public double getDistanceIn() { return distanceIn; }
    public double getX() { return x; }
    public double getY() { return y; }
    public double getHeadingDeg() { return Math.toDegrees(heading); }
    /** Limelight correction of the aim point (field in). */
    public double getOffsetX() { return offsetX; }
    public double getOffsetY() { return offsetY; }
    /** What the last Limelight picture did, for telemetry. */
    public String getLastNote() { return lastNote; }
    public int getAccepted() { return accepted; }
    public int getRejected() { return rejected; }
}
