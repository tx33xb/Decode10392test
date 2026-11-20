package org.firstinspires.ftc.teamcode.vision;

/**
 * Filtered HIVE target, ready for the shooter or autonomous code. Immutable.
 *
 * Coordinates: robot frame, origin at the robot's center of rotation on the floor, x forward, y left, z up,
 * inches (same axes as Pinpoint / Pedro). Distances and aim angles are measured from the aim origin
 * ({@link TargetTracker#AIM_ORIGIN}, normally the shooter's exit point).
 * Horizontal angle: + = target is to the left (turn counter-clockwise). Vertical angle: + = target is above.
 */
public final class TargetData {

    public enum Status {
        /** No target. */
        NONE,
        /** Seeing a CELL but not yet for enough frames to trust. */
        ACQUIRING,
        /** Seeing the CELL steadily. */
        LOCKED,
        /** Lost sight briefly; showing the last good value. */
        HOLDING
    }

    public static final TargetData NONE = new TargetData(Status.NONE, null, Vec3.ZERO, Vec3.ZERO, 0, 0, 0);

    public final Status status;
    /** CELL being targeted, or null when {@link Status#NONE}. */
    public final Cell cell;
    /** Aim point relative to the robot (robot frame, inches). */
    public final Vec3 position;
    /** Aim point relative to the aim origin (robot axes, inches). */
    public final Vec3 fromAimOrigin;
    public final double horizontalDistance, distance3d, heightAboveAimOrigin;
    public final double horizontalAngleDeg, verticalAngleDeg;
    /** Tags used in the last accepted frame. */
    public final int tagCount;
    /** 0..1: how much to trust this (frames tracked, tags seen, freshness). */
    public final double confidence;
    /** ms since the last accepted measurement. */
    public final long ageMs;

    TargetData(Status status, Cell cell, Vec3 position, Vec3 aimOrigin,
               int tagCount, double confidence, long ageMs) {
        this.status = status;
        this.cell = cell;
        this.position = position;
        this.fromAimOrigin = position.minus(aimOrigin);
        this.horizontalDistance = Math.hypot(fromAimOrigin.x, fromAimOrigin.y);
        this.distance3d = fromAimOrigin.norm();
        this.heightAboveAimOrigin = fromAimOrigin.z;
        this.horizontalAngleDeg = Math.toDegrees(Math.atan2(fromAimOrigin.y, fromAimOrigin.x));
        this.verticalAngleDeg = Math.toDegrees(Math.atan2(fromAimOrigin.z, horizontalDistance));
        this.tagCount = tagCount;
        this.confidence = confidence;
        this.ageMs = ageMs;
    }

    /** True while there is a target to use (LOCKED or HOLDING). ACQUIRING is not yet trusted. */
    public boolean isValid() {
        return status == Status.LOCKED || status == Status.HOLDING;
    }

    /**
     * Aim point on the field, given the robot's field pose (e.g. from Pedro's follower), in the same units and
     * axes as that pose. Heading in radians, counter-clockwise positive. z = height above the floor.
     */
    public Vec3 fieldPosition(double robotX, double robotY, double robotHeadingRad) {
        double c = Math.cos(robotHeadingRad), s = Math.sin(robotHeadingRad);
        return new Vec3(robotX + position.x * c - position.y * s,
                        robotY + position.x * s + position.y * c,
                        position.z);
    }
}
