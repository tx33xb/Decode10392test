package org.firstinspires.ftc.teamcode.vision;

import java.util.ArrayList;
import java.util.Collections;
import java.util.EnumMap;
import java.util.List;
import java.util.Map;
import java.util.function.LongToDoubleFunction;

/**
 * Picks one CELL from the tags in view and turns its per-tag opening estimates into a steady {@link TargetData}.
 *
 * Each frame: estimate the opening from every usable tag, drop estimates that are out of range or disagree with
 * the rest of their cluster, average what's left (weighted by tag size), stick with the current CELL while it's
 * visible, ignore sudden jumps unless they persist, and smooth.
 */
public class TargetTracker {

    // ---------- Shooter geometry (MEASURE) ----------

    /** Point distances and aim angles are measured from, normally the shooter exit, in the robot frame (in). */
    public static Vec3 AIM_ORIGIN = Vec3.ZERO;

    // ---------- Rejection ----------

    /** Estimates farther than this (horizontal, in) are ignored. The field is 144 in square. */
    public static double MAX_RANGE_IN = 200.0;
    /** Tags whose estimate is farther than this (in) from their cluster's average are dropped. */
    public static double CLUSTER_AGREEMENT_IN = 4.0;
    /**
     * When true, only tags facing down (z axis within {@link #MAX_TAG_TILT_DEG} of straight up) count, as on a
     * CELL that is facing up. Off until the real tilt of a scoring CELL is measured with the test OpMode.
     */
    public static boolean REQUIRE_LEVEL_TAG = false;
    public static double MAX_TAG_TILT_DEG = 30.0;

    // ---------- Stability ----------

    /** Smoothing time constant (s). Larger = steadier but slower to follow the robot moving. */
    public static double SMOOTHING_TIME_S = 0.15;
    /** A measurement this far (in) from the current target is a jump... */
    public static double JUMP_IN = 8.0;
    /** ...and is only accepted after showing up this many frames in a row. */
    public static int JUMP_CONFIRM_FRAMES = 3;
    /** Frames a CELL must be seen in a row before it's LOCKED. */
    public static int ACQUIRE_FRAMES = 3;
    /** Frames a different CELL must be seen in a row (with the current one out of view) before switching. */
    public static int SWITCH_CONFIRM_FRAMES = 5;
    /** After losing sight, keep reporting the last target this long (ms) as HOLDING, then drop it. */
    public static long HOLD_MS = 250;

    private Cell.Alliance allianceFilter = null;
    private Cell cellFilter = null;
    /** Turret angle (rad, + = counter-clockwise) at a given wall-clock ms; 0 = camera not on a turret. */
    private LongToDoubleFunction turretAngleAt = t -> 0.0;

    private Cell cell = null;
    private Vec3 filtered = null;
    private long lastAcceptedMs = 0;
    private int framesTracked = 0;
    private int lastTagCount = 0;
    private int jumpFrames = 0;
    private Cell pendingCell = null;
    private int pendingFrames = 0;

    private List<TargetSolver.OpeningEstimate> lastEstimates = Collections.emptyList();
    private double lastSpreadIn = 0.0;
    private TargetData target = TargetData.NONE;

    /** Only track this alliance's CELLS; null = any. */
    public void setAlliance(Cell.Alliance alliance) {
        allianceFilter = alliance;
        if (cell != null && alliance != null && cell.alliance != alliance) reset();
    }

    /**
     * Where the turret pointed at a given time (wall-clock ms, radians, + = counter-clockwise), so each frame is
     * turned back by the angle the turret had when that picture was taken. E.g. {@code HiveLocalizer::turretAngleAt}.
     */
    public void setTurretAngleSource(LongToDoubleFunction source) {
        turretAngleAt = source == null ? t -> 0.0 : source;
    }

    /** Only track this CELL; null = pick automatically. */
    public void setCell(Cell only) {
        cellFilter = only;
        if (cell != null && only != null && cell != only) reset();
    }

    public void reset() {
        cell = null;
        filtered = null;
        framesTracked = 0;
        jumpFrames = 0;
        pendingCell = null;
        pendingFrames = 0;
        target = TargetData.NONE;
    }

    public void update(LimelightVision vision) {
        update(vision.getTags(), vision.isNewFrame(), System.currentTimeMillis());
    }

    /**
     * @param tags     tags in the latest fresh frame (empty if none or stale)
     * @param newFrame whether this is a frame not seen before; repeated frames only age the target
     * @param nowMs    System.currentTimeMillis(), the clock Limelight frame times use
     */
    public void update(List<TagObservation> tags, boolean newFrame, long nowMs) {
        if (newFrame) processFrame(tags);
        target = buildTarget(nowMs);
    }

    private void processFrame(List<TagObservation> tags) {
        // Per-tag estimates, grouped by CELL.
        Map<Cell, List<TargetSolver.OpeningEstimate>> byCell = new EnumMap<>(Cell.class);
        List<TargetSolver.OpeningEstimate> all = new ArrayList<>();
        double minUp = Math.cos(Math.toRadians(MAX_TAG_TILT_DEG));
        for (TagObservation obs : tags) {
            Transform3d robotFromCamera = CameraMount.robotFromCamera(turretAngleAt.applyAsDouble(obs.captureMs));
            TargetSolver.OpeningEstimate e = TargetSolver.estimate(obs, robotFromCamera);
            if (e == null) continue;
            all.add(e);
            if (allianceFilter != null && e.tag.alliance != allianceFilter) continue;
            if (cellFilter != null && e.tag.cell != cellFilter) continue;
            if (Math.hypot(e.aimPointRobot.x, e.aimPointRobot.y) > MAX_RANGE_IN) continue;
            if (REQUIRE_LEVEL_TAG && e.tagZAxisRobot.z < minUp) continue;
            List<TargetSolver.OpeningEstimate> list = byCell.get(e.tag.cell);
            if (list == null) byCell.put(e.tag.cell, list = new ArrayList<>());
            list.add(e);
        }
        lastEstimates = Collections.unmodifiableList(all);

        // Stick with the current CELL while it's visible; otherwise only switch after it's been seen steadily.
        Cell chosen;
        if (cell != null && byCell.containsKey(cell)) {
            chosen = cell;
            pendingCell = null;
            pendingFrames = 0;
        } else {
            Cell best = bestCell(byCell);
            if (best == null) {
                pendingCell = null;
                pendingFrames = 0;
                return;
            }
            pendingFrames = best == pendingCell ? pendingFrames + 1 : 1;
            pendingCell = best;
            if (cell != null && pendingFrames < SWITCH_CONFIRM_FRAMES) return;
            chosen = best;
        }

        List<TargetSolver.OpeningEstimate> estimates = byCell.get(chosen);
        Vec3 measured = combine(estimates);

        if (chosen != cell) {
            cell = chosen;
            filtered = measured;
            framesTracked = 1;
            jumpFrames = 0;
            pendingCell = null;
            pendingFrames = 0;
            lastAcceptedMs = estimates.get(0).timestampMs;
            return;
        }

        if (filtered != null && measured.minus(filtered).norm() > JUMP_IN) {
            if (++jumpFrames < JUMP_CONFIRM_FRAMES) return;
            filtered = measured; // it persisted, so it's real: restart from it
            framesTracked = 1;
        } else {
            double dt = filtered == null ? 0.0 : (estimates.get(0).timestampMs - lastAcceptedMs) / 1000.0;
            double alpha = filtered == null || SMOOTHING_TIME_S <= 0 ? 1.0
                    : 1.0 - Math.exp(-Math.max(dt, 0.0) / SMOOTHING_TIME_S);
            filtered = filtered == null ? measured : filtered.lerp(measured, alpha);
            framesTracked++;
        }
        jumpFrames = 0;
        lastAcceptedMs = estimates.get(0).timestampMs;
    }

    /** Most tags first, then nearest. */
    private static Cell bestCell(Map<Cell, List<TargetSolver.OpeningEstimate>> byCell) {
        Cell best = null;
        int bestCount = 0;
        double bestDist = Double.MAX_VALUE;
        for (Map.Entry<Cell, List<TargetSolver.OpeningEstimate>> entry : byCell.entrySet()) {
            int count = entry.getValue().size();
            double dist = Double.MAX_VALUE;
            for (TargetSolver.OpeningEstimate e : entry.getValue()) {
                dist = Math.min(dist, Math.hypot(e.aimPointRobot.x, e.aimPointRobot.y));
            }
            if (count > bestCount || (count == bestCount && dist < bestDist)) {
                best = entry.getKey();
                bestCount = count;
                bestDist = dist;
            }
        }
        return best;
    }

    /** Area-weighted average of one cluster's estimates, after dropping ones that disagree with the rest. */
    private Vec3 combine(List<TargetSolver.OpeningEstimate> estimates) {
        Vec3 mean = weightedMean(estimates);
        lastSpreadIn = 0.0;
        for (TargetSolver.OpeningEstimate e : estimates) {
            lastSpreadIn = Math.max(lastSpreadIn, e.aimPointRobot.minus(mean).norm());
        }
        lastTagCount = estimates.size();
        if (lastSpreadIn <= CLUSTER_AGREEMENT_IN) return mean;

        List<TargetSolver.OpeningEstimate> agreeing = new ArrayList<>();
        for (TargetSolver.OpeningEstimate e : estimates) {
            if (e.aimPointRobot.minus(mean).norm() <= CLUSTER_AGREEMENT_IN) agreeing.add(e);
        }
        if (agreeing.isEmpty()) {
            // Nothing agrees: trust the biggest (closest, sharpest) tag alone.
            TargetSolver.OpeningEstimate biggest = estimates.get(0);
            for (TargetSolver.OpeningEstimate e : estimates) {
                if (e.areaPercent > biggest.areaPercent) biggest = e;
            }
            lastTagCount = 1;
            return biggest.aimPointRobot;
        }
        lastTagCount = agreeing.size();
        return weightedMean(agreeing);
    }

    private static Vec3 weightedMean(List<TargetSolver.OpeningEstimate> estimates) {
        double wx = 0, wy = 0, wz = 0, total = 0;
        for (TargetSolver.OpeningEstimate e : estimates) {
            double w = Math.max(e.areaPercent, 1e-6);
            wx += e.aimPointRobot.x * w;
            wy += e.aimPointRobot.y * w;
            wz += e.aimPointRobot.z * w;
            total += w;
        }
        return new Vec3(wx / total, wy / total, wz / total);
    }

    private TargetData buildTarget(long nowMs) {
        if (cell == null || filtered == null) return TargetData.NONE;
        long ageMs = nowMs - lastAcceptedMs;
        if (ageMs > HOLD_MS) {
            reset();
            return TargetData.NONE;
        }

        TargetData.Status status;
        if (ageMs > LimelightVision.MAX_STALENESS_MS) status = TargetData.Status.HOLDING;
        else if (framesTracked >= ACQUIRE_FRAMES) status = TargetData.Status.LOCKED;
        else status = TargetData.Status.ACQUIRING;

        // Confidence: grows with frames tracked and tags agreeing, fades while holding.
        double settle = Math.min(1.0, framesTracked / (double) Math.max(ACQUIRE_FRAMES, 1));
        double tags = Math.min(1.0, 0.4 + 0.2 * lastTagCount);
        double fresh = 1.0 - Math.min(1.0, Math.max(0.0, ageMs - LimelightVision.MAX_STALENESS_MS)
                / (double) Math.max(HOLD_MS - LimelightVision.MAX_STALENESS_MS, 1));
        double confidence = settle * tags * fresh;

        return new TargetData(status, cell, filtered, AIM_ORIGIN, lastTagCount, confidence, ageMs);
    }

    public TargetData getTarget() {
        return target;
    }

    /** Every HIVE tag's own estimate from the last processed frame (before filtering), for checking offsets. */
    public List<TargetSolver.OpeningEstimate> getLastEstimates() {
        return lastEstimates;
    }

    /** Largest distance (in) between one tag's estimate and its cluster's average in the last frame. */
    public double getLastSpreadIn() {
        return lastSpreadIn;
    }
}
