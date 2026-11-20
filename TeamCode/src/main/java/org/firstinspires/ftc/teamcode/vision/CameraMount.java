package org.firstinspires.ftc.teamcode.vision;

/**
 * Where the Limelight sits on the robot. This is the ONLY place the camera's mounting (including its upward tilt)
 * is applied: targeting reads the Limelight's camera-space pose, which the Limelight web UI's
 * "camera pose in robot space" setting does not touch, so that setting is never used.
 *
 * Robot frame (same axes as Pinpoint / Pedro): origin at the robot's center of rotation on the floor,
 * x forward, y left, z up, inches.
 */
public final class CameraMount {

    // ---------- MEASURE THESE ON THE ROBOT (all 0 until measured) ----------

    // Lens center relative to the robot center, inches.
    public static double FORWARD_IN = 0.0;   // + = in front of robot center
    public static double LEFT_IN    = 0.0;   // + = left of robot center
    public static double HEIGHT_IN  = 0.0;   // above the floor

    // Camera aim, degrees.
    public static double PITCH_UP_DEG = 0.0; // + = tilted up from level
    public static double YAW_LEFT_DEG = 0.0; // + = turned left from straight ahead
    public static double ROLL_DEG     = 0.0; // + = camera rolled clockwise seen from behind (its left side up)

    /** Set true once the numbers above are measured; the test OpMode warns until then. */
    public static boolean MEASURED = false;

    private CameraMount() {}

    /**
     * T_robot_camera: maps a point in the Limelight's camera frame (x right, y down, z out of the lens) into the
     * robot frame. Rebuilt on each call so values edited at runtime take effect.
     */
    public static Transform3d robotFromCamera() {
        // Camera axes written in the robot frame for a level, forward-facing camera:
        // camera x (right) = robot -y, camera y (down) = robot -z, camera z (out of lens) = robot +x.
        Transform3d level = Transform3d.fromAxes(new Vec3(0, -1, 0), new Vec3(0, 0, -1), new Vec3(1, 0, 0));
        // Tilting the lens up turns robot +x toward +z, which is a negative rotation about robot +y (left).
        Transform3d aim = Transform3d.rotZ(Math.toRadians(YAW_LEFT_DEG))
                .then(Transform3d.rotY(-Math.toRadians(PITCH_UP_DEG)))
                .then(Transform3d.rotX(Math.toRadians(ROLL_DEG)));
        return Transform3d.translation(new Vec3(FORWARD_IN, LEFT_IN, HEIGHT_IN)).then(aim).then(level);
    }
}
