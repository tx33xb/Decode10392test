package org.firstinspires.ftc.teamcode.vision;

/**
 * Rigid transform: a rotation followed by a translation. {@code T_a_b} maps a point written in frame b
 * into frame a:  p_a = R * p_b + t.  Compose with {@code T_a_c = T_a_b.then(T_b_c)}.
 *
 * All rotations are right-handed (positive angle = counter-clockwise looking down the axis toward the origin).
 */
public final class Transform3d {

    public static final Transform3d IDENTITY = new Transform3d(new double[]{1, 0, 0, 0, 1, 0, 0, 0, 1}, Vec3.ZERO);

    // Row-major 3x3 rotation.
    private final double[] r;
    public final Vec3 translation;

    public Transform3d(double[] rowMajorRotation, Vec3 translation) {
        if (rowMajorRotation.length != 9) throw new IllegalArgumentException("rotation must have 9 entries");
        this.r = rowMajorRotation.clone();
        this.translation = translation;
    }

    public static Transform3d translation(Vec3 t) {
        return new Transform3d(IDENTITY.r, t);
    }

    public static Transform3d rotX(double rad) {
        double c = Math.cos(rad), s = Math.sin(rad);
        return new Transform3d(new double[]{1, 0, 0, 0, c, -s, 0, s, c}, Vec3.ZERO);
    }

    public static Transform3d rotY(double rad) {
        double c = Math.cos(rad), s = Math.sin(rad);
        return new Transform3d(new double[]{c, 0, s, 0, 1, 0, -s, 0, c}, Vec3.ZERO);
    }

    public static Transform3d rotZ(double rad) {
        double c = Math.cos(rad), s = Math.sin(rad);
        return new Transform3d(new double[]{c, -s, 0, s, c, 0, 0, 0, 1}, Vec3.ZERO);
    }

    /** Rotation only: maps each column (where frame b's x, y, z axes point, written in frame a). */
    public static Transform3d fromAxes(Vec3 xAxis, Vec3 yAxis, Vec3 zAxis) {
        return new Transform3d(new double[]{
                xAxis.x, yAxis.x, zAxis.x,
                xAxis.y, yAxis.y, zAxis.y,
                xAxis.z, yAxis.z, zAxis.z}, Vec3.ZERO);
    }

    /** p_a = R * p_b + t */
    public Vec3 apply(Vec3 p) {
        return rotate(p).plus(translation);
    }

    /** R * v, ignoring the translation (for directions). */
    public Vec3 rotate(Vec3 v) {
        return new Vec3(
                r[0] * v.x + r[1] * v.y + r[2] * v.z,
                r[3] * v.x + r[4] * v.y + r[5] * v.z,
                r[6] * v.x + r[7] * v.y + r[8] * v.z);
    }

    /** this ∘ next: first apply {@code next}, then this. */
    public Transform3d then(Transform3d next) {
        double[] o = next.r;
        double[] m = new double[9];
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                m[i * 3 + j] = r[i * 3] * o[j] + r[i * 3 + 1] * o[3 + j] + r[i * 3 + 2] * o[6 + j];
            }
        }
        return new Transform3d(m, apply(next.translation));
    }

    public Transform3d inverse() {
        double[] t = {r[0], r[3], r[6], r[1], r[4], r[7], r[2], r[5], r[8]};
        Transform3d rotInv = new Transform3d(t, Vec3.ZERO);
        return new Transform3d(t, rotInv.rotate(translation).negate());
    }

    /** Where this transform's z axis points, in the outer frame (e.g. which way a tag faces). */
    public Vec3 zAxis() {
        return new Vec3(r[2], r[5], r[8]);
    }
}
