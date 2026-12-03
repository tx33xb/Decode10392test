package org.firstinspires.ftc.teamcode.aiming;

import org.firstinspires.ftc.teamcode.vision.Cell;
import org.firstinspires.ftc.teamcode.vision.TargetSolver;
import org.firstinspires.ftc.teamcode.vision.Vec3;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Collections;
import java.util.EnumMap;
import java.util.Iterator;
import java.util.List;
import java.util.Map;

/**
 * Drift fix: keeps the odometry position honest using the HIVE CELL openings as landmarks.
 *
 * There is no hand-made field map. The robot builds its own in the odometry frame (the Pinpoint's, origin where it
 * was reset): the first good, steady looks at a CELL, taken while odometry has had little time to drift, set where
 * that CELL is. From then on, every sighting of a mapped CELL says where the robot must be; the difference from
 * odometry is the drift, and a fraction of it is taken out each frame.
 *
 * The fix is kept as an offset on top of the Pinpoint position ({@link #pose()}); the Pinpoint itself is never
 * reset, so driving code that reads it directly (line hold etc.) never sees a jump. Heading is not corrected: the
 * Pinpoint's IMU heading is far steadier than a heading from tags.
 *
 * Each loop: {@link #addPose} (odometry + turret angle now), then the tracker's update, then {@link #update} with
 * its per-tag estimates. Nothing here commands motors.
 */
public class HiveLocalizer {

    // ---------- Learning a CELL's position ----------

    /** Steady looks needed to place a CELL. */
    public static int LEARN_FRAMES = 15;
    /** Only learn from this close (horizontal, in): tag poses get less precise with distance. */
    public static double LEARN_MAX_RANGE_IN = 100.0;
    /** Only learn while the robot is nearly still (in/s, deg/s) and the turret too (deg/s). */
    public static double LEARN_MAX_SPEED_IN_S = 4.0;
    public static double LEARN_MAX_TURN_DEG_S = 15.0;
    public static double LEARN_MAX_TURRET_DEG_S = 15.0;
    /** The looks must agree within this (in) or learning starts over (something moved or a bad read). */
    public static double LEARN_MAX_SPREAD_IN = 2.0;

    // ---------- Correcting drift ----------

    /** Share of the measured drift removed per frame. Larger = faster fix, but more jitter from noisy reads. */
    public static double CORRECTION_GAIN = 0.1;
    /** Only correct from this close (horizontal, in). */
    public static double CORRECT_MAX_RANGE_IN = 140.0;
    /** Moving faster than this blurs the picture and makes the time match less exact. */
    public static double CORRECT_MAX_SPEED_IN_S = 40.0;
    public static double CORRECT_MAX_TURN_DEG_S = 90.0;
    public static double CORRECT_MAX_TURRET_DEG_S = 90.0;
    /** A sighting that disagrees with odometry by more than this (in) is treated as a bad read and ignored. */
    public static double MAX_DRIFT_IN = 18.0;

    /** One CELL's tags must agree within this (in) to be used. */
    public static double CLUSTER_AGREEMENT_IN = 4.0;
    /** How much odometry history is kept to match frames to the moment they were taken (ms). */
    public static long HISTORY_MS = 1000;

    /** Robot position and heading in the odometry frame (inches, radians counter-clockwise). */
    public static final class Pose {
        public final double x, y, heading;

        public Pose(double x, double y, double heading) {
            this.x = x;
            this.y = y;
            this.heading = heading;
        }

        /** A robot-frame point (x forward, y left) written in the odometry frame. */
        public Vec3 toField(Vec3 robotPoint) {
            double c = Math.cos(heading), s = Math.sin(heading);
            return new Vec3(x + robotPoint.x * c - robotPoint.y * s, y + robotPoint.x * s + robotPoint.y * c,
                    robotPoint.z);
        }

        /** An odometry-frame point written in the robot frame (x forward, y left). */
        public Vec3 toRobot(Vec3 fieldPoint) {
            double c = Math.cos(heading), s = Math.sin(heading);
            double dx = fieldPoint.x - x, dy = fieldPoint.y - y;
            return new Vec3(dx * c + dy * s, -dx * s + dy * c, fieldPoint.z);
        }
    }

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

    private static final class Learning {
        final List<Vec3> points = new ArrayList<>();
    }

    private final ArrayDeque<Sample> history = new ArrayDeque<>();
    private final Map<Cell, Vec3> map = new EnumMap<>(Cell.class);
    private final Map<Cell, Learning> learning = new EnumMap<>(Cell.class);
    private double offsetX = 0.0, offsetY = 0.0;
    private long lastCaptureMs = Long.MIN_VALUE;

    // For telemetry.
    private int accepted = 0, rejected = 0;
    private double lastDriftIn = 0.0;
    private String lastNote = "";

    /** Odometry (Pinpoint frame, inches, radians) and turret angle (radians) right now. Call every loop. */
    public void addPose(long nowMs, double x, double y, double headingRad, double turretRad) {
        history.addLast(new Sample(nowMs, x, y, headingRad, turretRad));
        while (history.size() > 2 && history.peekFirst().ms < nowMs - HISTORY_MS) history.removeFirst();
    }

    /** Corrected robot pose now (odometry + drift fix). */
    public Pose pose() {
        Sample s = history.peekLast();
        if (s == null) return new Pose(offsetX, offsetY, 0.0);
        return new Pose(s.x + offsetX, s.y + offsetY, s.heading);
    }

    /** Turret angle (rad) at a wall-clock ms, from history; for {@code TargetTracker.setTurretAngleSource}. */
    public double turretAngleAt(long ms) {
        Sample[] ab = around(ms);
        if (ab == null) return history.isEmpty() ? 0.0 : history.peekLast().turret;
        return lerp(ab[0].turret, ab[1].turret, fraction(ab, ms));
    }

    /** Learned CELL opening position in the odometry frame, or null if not learned yet. */
    public Vec3 cellPosition(Cell cell) {
        return map.get(cell);
    }

    public Map<Cell, Vec3> getMap() {
        return Collections.unmodifiableMap(map);
    }

    /** Learning progress for a CELL, 0..1 (1 = placed). */
    public double learnProgress(Cell cell) {
        if (map.containsKey(cell)) return 1.0;
        Learning l = learning.get(cell);
        return l == null ? 0.0 : l.points.size() / (double) Math.max(LEARN_FRAMES, 1);
    }

    /** Forgets the map and the correction (e.g. after the Pinpoint is reset). */
    public void reset() {
        map.clear();
        learning.clear();
        offsetX = offsetY = 0.0;
        accepted = rejected = 0;
        lastDriftIn = 0.0;
        lastNote = "";
    }

    /** Uses the tracker's per-tag estimates from its latest frame ({@code TargetTracker.getLastEstimates()}). */
    public void update(List<TargetSolver.OpeningEstimate> estimates) {
        if (estimates.isEmpty()) return;
        long captureMs = estimates.get(0).captureMs;
        if (captureMs == lastCaptureMs) return; // same frame as last loop
        lastCaptureMs = captureMs;

        Sample[] ab = around(captureMs);
        if (ab == null) {
            lastNote = "frame older than history";
            return;
        }
        double f = fraction(ab, captureMs);
        // Pose when the picture was taken, with the correction as it is now (it changes slowly).
        Pose then = new Pose(lerp(ab[0].x, ab[1].x, f) + offsetX, lerp(ab[0].y, ab[1].y, f) + offsetY,
                lerpAngle(ab[0].heading, ab[1].heading, f));
        double[] motion = motionAt(captureMs);
        double speed = motion[0], turnDegS = motion[1], turretDegS = motion[2];

        Map<Cell, List<TargetSolver.OpeningEstimate>> byCell = new EnumMap<>(Cell.class);
        for (TargetSolver.OpeningEstimate e : estimates) {
            List<TargetSolver.OpeningEstimate> list = byCell.get(e.tag.cell);
            if (list == null) byCell.put(e.tag.cell, list = new ArrayList<>());
            list.add(e);
        }

        for (Map.Entry<Cell, List<TargetSolver.OpeningEstimate>> entry : byCell.entrySet()) {
            Cell cell = entry.getKey();
            List<TargetSolver.OpeningEstimate> list = entry.getValue();
            Vec3 robotPoint = mean(list);
            if (spread(list, robotPoint) > CLUSTER_AGREEMENT_IN) {
                lastNote = cell + ": tags disagree";
                continue;
            }
            double range = Math.hypot(robotPoint.x, robotPoint.y);
            Vec3 seen = then.toField(robotPoint);
            Vec3 known = map.get(cell);

            if (known == null) {
                learn(cell, seen, list.size(), range, speed, turnDegS, turretDegS);
                continue;
            }
            if (range > CORRECT_MAX_RANGE_IN || speed > CORRECT_MAX_SPEED_IN_S || turnDegS > CORRECT_MAX_TURN_DEG_S
                    || turretDegS > CORRECT_MAX_TURRET_DEG_S) {
                lastNote = "moving / too far, not correcting";
                continue;
            }
            // Robot is off by (seen - known); move it the other way.
            double dx = known.x - seen.x, dy = known.y - seen.y;
            lastDriftIn = Math.hypot(dx, dy);
            if (lastDriftIn > MAX_DRIFT_IN) {
                rejected++;
                lastNote = String.format("%s: %.1f in off, ignored as a bad read", cell, lastDriftIn);
                continue;
            }
            offsetX += CORRECTION_GAIN * dx;
            offsetY += CORRECTION_GAIN * dy;
            accepted++;
            lastNote = String.format("%s: %.1f in drift", cell, lastDriftIn);
        }
    }

    private void learn(Cell cell, Vec3 seen, int tags, double range, double speed, double turnDegS,
                       double turretDegS) {
        Learning l = learning.get(cell);
        if (l == null) learning.put(cell, l = new Learning());
        if (tags < 2 || range > LEARN_MAX_RANGE_IN || speed > LEARN_MAX_SPEED_IN_S
                || turnDegS > LEARN_MAX_TURN_DEG_S || turretDegS > LEARN_MAX_TURRET_DEG_S) {
            lastNote = cell + ": hold still within " + (int) LEARN_MAX_RANGE_IN + " in, 2+ tags, to place it";
            return;
        }
        l.points.add(seen);
        Vec3 m = meanOf(l.points);
        for (Vec3 p : l.points) {
            if (Math.hypot(p.x - m.x, p.y - m.y) > LEARN_MAX_SPREAD_IN) {
                l.points.clear();
                lastNote = cell + ": looks disagreed, starting over";
                return;
            }
        }
        lastNote = String.format("%s: placing %d/%d", cell, l.points.size(), LEARN_FRAMES);
        if (l.points.size() >= LEARN_FRAMES) {
            map.put(cell, m);
            learning.remove(cell);
            lastNote = cell + ": placed";
        }
    }

    public double getOffsetX() { return offsetX; }
    public double getOffsetY() { return offsetY; }
    public int getAccepted() { return accepted; }
    public int getRejected() { return rejected; }
    /** Last drift measured from a mapped CELL (in). */
    public double getLastDriftIn() { return lastDriftIn; }
    /** What the last frame did, for telemetry. */
    public String getLastNote() { return lastNote; }

    // ---------- helpers ----------

    /** The two history samples around ms, or null if ms is outside the history. */
    private Sample[] around(long ms) {
        Sample prev = null;
        for (Iterator<Sample> it = history.iterator(); it.hasNext(); ) {
            Sample s = it.next();
            if (s.ms >= ms) return prev == null ? (s.ms == ms ? new Sample[]{s, s} : null) : new Sample[]{prev, s};
            prev = s;
        }
        // Newer than the last sample (clocks a few ms apart): use the latest.
        return prev != null && ms - prev.ms < 50 ? new Sample[]{prev, prev} : null;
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

    private static double fraction(Sample[] ab, long ms) {
        return ab[1].ms == ab[0].ms ? 0.0 : (ms - ab[0].ms) / (double) (ab[1].ms - ab[0].ms);
    }

    private static double lerp(double a, double b, double f) {
        return a + (b - a) * f;
    }

    private static double lerpAngle(double a, double b, double f) {
        return a + wrap(b - a) * f;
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

    private static Vec3 meanOf(List<Vec3> points) {
        double x = 0, y = 0, z = 0;
        for (Vec3 p : points) {
            x += p.x;
            y += p.y;
            z += p.z;
        }
        return new Vec3(x / points.size(), y / points.size(), z / points.size());
    }
}
