package org.firstinspires.ftc.teamcode.aiming;

import org.firstinspires.ftc.teamcode.vision.CameraMount;
import org.firstinspires.ftc.teamcode.vision.Cell;
import org.firstinspires.ftc.teamcode.vision.TargetData;
import org.firstinspires.ftc.teamcode.vision.Vec3;

/**
 * Where the turret should point to face the HIVE CELL opening.
 *
 * MAP (preferred): once {@link HiveLocalizer} has placed the CELL, the angle comes from the drift-fixed odometry
 * pose. It updates every loop, keeps aiming while the robot turns or the tags leave the picture, and has no
 * camera delay. VISION (fallback, before the CELL is placed): straight from the Limelight's current target.
 *
 * Aims from the turret's axis ({@link CameraMount#TURRET_PIVOT_FORWARD_IN} / LEFT); a shooter exit off that axis
 * would need a small extra correction. Commands nothing itself: pass {@link #getAngleDeg()} to
 * {@link Turret#aimAt}.
 */
public class TurretAim {

    public enum Source {
        /** Nothing to aim at. */
        NONE,
        /** From the learned map and the odometry pose. */
        MAP,
        /** Straight from the Limelight (CELL not placed yet). */
        VISION
    }

    private final Cell.Alliance alliance; // null = any
    private Cell cell = null;             // CELL being aimed at
    private Source source = Source.NONE;
    private double angleDeg = 0.0;
    private double distanceIn = 0.0;

    /** @param alliance only aim at this alliance's HIVE; null = whichever CELL the Limelight tracks */
    public TurretAim(Cell.Alliance alliance) {
        this.alliance = alliance;
    }

    /** Call every loop after the localizer and tracker updates. */
    public void update(HiveLocalizer localizer, TargetData target) {
        // Aim at the CELL the Limelight is tracking; remember it while it's out of view.
        if (target.cell != null && (alliance == null || target.cell.alliance == alliance)) cell = target.cell;
        if (cell == null && alliance != null) cell = nearestMapped(localizer);

        Vec3 pivot = new Vec3(CameraMount.TURRET_PIVOT_FORWARD_IN, CameraMount.TURRET_PIVOT_LEFT_IN, 0.0);
        Vec3 mapped = cell == null ? null : localizer.cellPosition(cell);
        Vec3 robotPoint;
        if (mapped != null) {
            robotPoint = localizer.pose().toRobot(mapped);
            source = Source.MAP;
        } else if (target.isValid() && target.cell == cell) {
            robotPoint = target.position;
            source = Source.VISION;
        } else {
            source = Source.NONE;
            return;
        }
        Vec3 fromPivot = robotPoint.minus(pivot);
        angleDeg = Math.toDegrees(Math.atan2(fromPivot.y, fromPivot.x));
        distanceIn = Math.hypot(fromPivot.x, fromPivot.y);
    }

    private Cell nearestMapped(HiveLocalizer localizer) {
        Cell best = null;
        double bestDist = Double.MAX_VALUE;
        HiveLocalizer.Pose pose = localizer.pose();
        for (Cell c : Cell.values()) {
            Vec3 p = localizer.cellPosition(c);
            if (p == null || c.alliance != alliance) continue;
            double d = Math.hypot(p.x - pose.x, p.y - pose.y);
            if (d < bestDist) {
                best = c;
                bestDist = d;
            }
        }
        return best;
    }

    public Source getSource() {
        return source;
    }

    public boolean hasAim() {
        return source != Source.NONE;
    }

    /** Turret angle that faces the CELL (deg, robot frame, + = left). Valid while {@link #hasAim()}. */
    public double getAngleDeg() {
        return angleDeg;
    }

    /** Horizontal distance from the turret axis to the opening (in). */
    public double getDistanceIn() {
        return distanceIn;
    }

    public Cell getCell() {
        return cell;
    }
}
