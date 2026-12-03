package org.firstinspires.ftc.teamcode.aiming;

import org.firstinspires.ftc.teamcode.vision.CameraMount;
import org.firstinspires.ftc.teamcode.vision.Cell;
import org.firstinspires.ftc.teamcode.vision.TargetSolver;
import org.firstinspires.ftc.teamcode.vision.Vec3;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.EnumMap;
import java.util.List;
import java.util.Map;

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
 * The robot starts at the START pose and odometry always drives the aim. The Limelight ({@link #correct}) only fixes
 * small drift: every sighting of an UP CELL (either HIVE) pulls a share of the difference out; a big disagreement is
 * ignored as a bad read. Heading always comes from the Pinpoint and is never changed by the Limelight.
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
     * Field pose at INIT (x, y in, heading deg). An auto can write its last pose here so TeleOp continues from it,
     * like last year's AutoToTeleTransfer. Default: back against the middle of the audience wall, facing the far side.
     */
    public static double START_X = 72.0, START_Y = 9.0, START_HEADING_DEG = 90.0;
    /** Pose set by the reset button: robot placed here by hand (same default as the start). */
    public static double RESET_X = 72.0, RESET_Y = 9.0, RESET_HEADING_DEG = 90.0;

    // ---------- Limelight: drift fix ----------

    /** Share of the measured drift removed per frame. Larger = faster fix, but more jitter from noisy reads. */
    public static double CORRECTION_GAIN = 0.1;
    public static double CORRECT_MAX_RANGE_IN = 140.0;
    /** Moving faster than this blurs the picture and makes the time match less exact. */
    public static double CORRECT_MAX_SPEED_IN_S = 40.0;
    public static double CORRECT_MAX_TURN_DEG_S = 90.0;
    public static double CORRECT_MAX_TURRET_DEG_S = 90.0;
    /** A sighting that disagrees by more than this (in) is treated as a bad read and ignored. */
    public static double MAX_DRIFT_IN = 18.0;

    /** Only use a CELL whose opening is within this (in) of the up height: a tipped-down CELL is much lower. */
    public static double UP_HEIGHT_TOL_IN = 8.0;
    /** One CELL's tags must agree within this (in) to be used. */
    public static double CLUSTER_AGREEMENT_IN = 4.0;
    /** Odometry history kept to match each picture to the moment it was taken (ms). */
    public static long HISTORY_MS = 1000;

    private final Cell.Alliance alliance;

    // field pose = origin + rotate(originHeading) * odometry pose (odometry = Pinpoint, zeroed at INIT)
    private double originX, originY, originHeading;
    private double x, y, heading; // current field pose (in, rad)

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
    private String lastNote = "";

    public FieldAim(Cell.Alliance alliance) {
        this.alliance = alliance;
        setPose(START_X, START_Y, Math.toRadians(START_HEADING_DEG), 0, 0, 0);
        cell = cellFor(START_Y < SPLIT_Y ? Cell.Side.AUDIENCE : Cell.Side.FAR);
    }

    /**
     * Call every loop with the odometry pose (Pinpoint: x forward, y left at its reset, in; heading rad, CCW +) and
     * the turret angle (rad), stamped with System.currentTimeMillis() (the clock Limelight frame times use).
     */
    public void update(long nowMs, double odoX, double odoY, double odoHeading, double turretRad) {
        history.addLast(new Sample(nowMs, odoX, odoY, odoHeading, turretRad));
        while (history.size() > 2 && history.peekFirst().ms < nowMs - HISTORY_MS) history.removeFirst();
        update(odoX, odoY, odoHeading);
    }

    private void update(double odoX, double odoY, double odoHeading) {
        double c = Math.cos(originHeading), s = Math.sin(originHeading);
        x = originX + odoX * c - odoY * s;
        y = originY + odoX * s + odoY * c;
        heading = originHeading + odoHeading;

        if (cell.side == Cell.Side.AUDIENCE && y > SPLIT_Y + SPLIT_HYSTERESIS_IN) cell = cellFor(Cell.Side.FAR);
        else if (cell.side == Cell.Side.FAR && y < SPLIT_Y - SPLIT_HYSTERESIS_IN) cell = cellFor(Cell.Side.AUDIENCE);

        // Aim point in the robot frame (x forward, y left), then from the turret's axis.
        Vec3 aim = aimPoint(cell);
        double dx = aim.x - x, dy = aim.y - y;
        double ch = Math.cos(heading), sh = Math.sin(heading);
        double fx = dx * ch + dy * sh - CameraMount.TURRET_PIVOT_FORWARD_IN;
        double fy = -dx * sh + dy * ch - CameraMount.TURRET_PIVOT_LEFT_IN;
        turretDeg = Math.toDegrees(Math.atan2(fy, fx));
        distanceIn = Math.hypot(fx, fy);
    }

    /** Field pose reset: the robot has been placed at the RESET pose. Pass the current odometry pose. */
    public void resetPose(double odoX, double odoY, double odoHeading) {
        setPose(RESET_X, RESET_Y, Math.toRadians(RESET_HEADING_DEG), odoX, odoY, odoHeading);
        update(odoX, odoY, odoHeading);
    }

    /**
     * Limelight drift fix. Pass the tracker's per-tag estimates ({@code TargetTracker.getLastEstimates()}) every
     * loop. Every UP CELL in view (either HIVE) is a landmark; each look removes {@link #CORRECTION_GAIN} of the
     * drift. Needs a measured camera mount.
     */
    public void correct(List<TargetSolver.OpeningEstimate> estimates) {
        if (estimates.isEmpty()) return;
        long captureMs = estimates.get(0).captureMs;
        if (captureMs == lastCaptureMs) return; // same picture as last loop
        lastCaptureMs = captureMs;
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
        double speed = motion[0], turnDegS = motion[1], turretDegS = motion[2];

        // Field pose when the picture was taken (with the origin as it is now; it changes slowly).
        double c = Math.cos(originHeading), s = Math.sin(originHeading);
        double thenX = originX + then.x * c - then.y * s;
        double thenY = originY + then.x * s + then.y * c;
        double thenHeading = originHeading + then.heading;
        double ch = Math.cos(thenHeading), sh = Math.sin(thenHeading);

        Map<Cell, List<TargetSolver.OpeningEstimate>> byCell = new EnumMap<>(Cell.class);
        for (TargetSolver.OpeningEstimate e : estimates) {
            List<TargetSolver.OpeningEstimate> list = byCell.get(e.tag.cell);
            if (list == null) byCell.put(e.tag.cell, list = new ArrayList<>());
            list.add(e);
        }

        for (Map.Entry<Cell, List<TargetSolver.OpeningEstimate>> entry : byCell.entrySet()) {
            Cell seenCell = entry.getKey();
            List<TargetSolver.OpeningEstimate> list = entry.getValue();
            Vec3 robotPoint = mean(list);
            if (spread(list, robotPoint) > CLUSTER_AGREEMENT_IN) {
                lastNote = seenCell + ": tags disagree";
                continue;
            }
            Vec3 known = aimPoint(seenCell);
            if (Math.abs(robotPoint.z - known.z) > UP_HEIGHT_TOL_IN) {
                lastNote = String.format("%s tipped down (opening %.0f in up), not used", seenCell, robotPoint.z);
                continue;
            }
            double range = Math.hypot(robotPoint.x, robotPoint.y);
            // Where the picture puts the CELL on the field; the robot is off by (known - seen).
            double dx = known.x - (thenX + robotPoint.x * ch - robotPoint.y * sh);
            double dy = known.y - (thenY + robotPoint.x * sh + robotPoint.y * ch);

            if (range > CORRECT_MAX_RANGE_IN || speed > CORRECT_MAX_SPEED_IN_S || turnDegS > CORRECT_MAX_TURN_DEG_S
                    || turretDegS > CORRECT_MAX_TURRET_DEG_S) {
                lastNote = "moving / too far, not correcting";
                continue;
            }
            double drift = Math.hypot(dx, dy);
            if (drift > MAX_DRIFT_IN) {
                rejected++;
                lastNote = String.format("%s: %.1f in off, ignored as a bad read", seenCell, drift);
                continue;
            }
            originX += CORRECTION_GAIN * dx;
            originY += CORRECTION_GAIN * dy;
            accepted++;
            lastNote = String.format("%s: %.1f in drift", seenCell, drift);
        }
        Sample now = history.peekLast();
        update(now.x, now.y, now.heading);
    }

    /** Turret angle (rad) at a wall-clock ms, from history; for {@code TargetTracker.setTurretAngleSource}. */
    public double turretAngleAt(long ms) {
        Sample sample = sampleAt(ms);
        if (sample != null) return sample.turret;
        return history.isEmpty() ? 0.0 : history.peekLast().turret;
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
        if (a == null) a = history.peekFirst();
        if (b == null) b = history.peekLast();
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

    private static Vec3 mean(List<TargetSolver.OpeningEstimate> list) {
        double x = 0, y = 0, z = 0;
        for (TargetSolver.OpeningEstimate e : list) {
            x += e.aimPointRobot.x;
            y += e.aimPointRobot.y;
            z += e.aimPointRobot.z;
        }
        return new Vec3(x / list.size(), y / list.size(), z / list.size());
    }

    private static double spread(List<TargetSolver.OpeningEstimate> list, Vec3 mean) {
        double max = 0;
        for (TargetSolver.OpeningEstimate e : list) max = Math.max(max, e.aimPointRobot.minus(mean).norm());
        return max;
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
    /** What the last Limelight picture did, for telemetry. */
    public String getLastNote() { return lastNote; }
    public int getAccepted() { return accepted; }
    public int getRejected() { return rejected; }
}
