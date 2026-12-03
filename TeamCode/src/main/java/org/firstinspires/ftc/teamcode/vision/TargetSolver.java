package org.firstinspires.ftc.teamcode.vision;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

/**
 * Turns one tag's camera-space pose into the robot-frame position of its CELL opening:
 *
 *     T_robot_opening = T_robot_camera * T_camera_tag * T_tag_opening
 *
 * T_robot_camera comes from {@link CameraMount} (the only place the camera tilt is applied), T_camera_tag from
 * the Limelight, and T_tag_opening from {@link TagOffsets}.
 */
public final class TargetSolver {

    // ---------- Limelight pose conventions (verify on the robot, see TESTING.md) ----------

    /**
     * How the Limelight's three pose angles combine. The SDK stores the pose array [x, y, z, a3, a4, a5] as
     * roll = a3, pitch = a4, yaw = a5. Limelight lists camera-space angles as rotations about the camera's
     * x, y, z axes in that order, so roll / pitch / yaw here mean about camera x / y / z.
     * true:  R = Rz(yaw) * Ry(pitch) * Rx(roll)   (Limelight's own helper library convention)
     * false: R = Rx(roll) * Ry(pitch) * Rz(yaw)
     */
    public static boolean ROTATION_Z_Y_X = true;

    /**
     * Fix-up from the Limelight's tag frame to the tag frame {@link TagOffsets} uses (x right, y down, z into the
     * tag). NONE if a tag squarely facing the camera reads all angles ≈ 0.
     */
    public enum TagFrameFix { NONE, FLIP_ABOUT_X, FLIP_ABOUT_Y }
    public static TagFrameFix TAG_FRAME_FIX = TagFrameFix.NONE;

    private TargetSolver() {}

    /** One tag's estimate of where its CELL opening is. */
    public static final class OpeningEstimate {
        public final HiveTag tag;
        /** Aim point (opening center + aim adjust) in the robot frame, inches. */
        public final Vec3 aimPointRobot;
        /** Tag center in the robot frame, inches. */
        public final Vec3 tagRobot;
        /** Direction the tag's z axis points in the robot frame; ≈ (0, 0, 1) when the tag is level facing down. */
        public final Vec3 tagZAxisRobot;
        public final double areaPercent;
        /** Wall-clock ms the frame was received (see {@link TagObservation#timestampMs}). */
        public final long timestampMs;
        /** Wall-clock ms the picture was taken (see {@link TagObservation#captureMs}). */
        public final long captureMs;

        OpeningEstimate(HiveTag tag, Vec3 aimPointRobot, Vec3 tagRobot, Vec3 tagZAxisRobot,
                        double areaPercent, long timestampMs, long captureMs) {
            this.tag = tag;
            this.aimPointRobot = aimPointRobot;
            this.tagRobot = tagRobot;
            this.tagZAxisRobot = tagZAxisRobot;
            this.areaPercent = areaPercent;
            this.timestampMs = timestampMs;
            this.captureMs = captureMs;
        }
    }

    /** Estimate for one observed tag with the turret at 0°, or null if it isn't a HIVE tag or has no 3D pose. */
    public static OpeningEstimate estimate(TagObservation obs) {
        return estimate(obs, CameraMount.robotFromCamera());
    }

    /** Same, with the camera's mounting at the moment the frame was taken (e.g. turned with the turret). */
    public static OpeningEstimate estimate(TagObservation obs, Transform3d robotFromCamera) {
        HiveTag tag = HiveTag.fromId(obs.id);
        if (tag == null || !obs.hasPose()) return null;
        Transform3d cameraFromTag = cameraFromTag(obs.targetPoseCameraSpace);
        return estimate(tag, cameraFromTag, robotFromCamera, obs.areaPercent, obs.timestampMs, obs.captureMs);
    }

    /** Pure math part, separate so it can be checked off the robot. */
    public static OpeningEstimate estimate(HiveTag tag, Transform3d cameraFromTag, Transform3d robotFromCamera,
                                           double areaPercent, long timestampMs) {
        return estimate(tag, cameraFromTag, robotFromCamera, areaPercent, timestampMs, timestampMs);
    }

    public static OpeningEstimate estimate(HiveTag tag, Transform3d cameraFromTag, Transform3d robotFromCamera,
                                           double areaPercent, long timestampMs, long captureMs) {
        Transform3d robotFromTag = robotFromCamera.then(cameraFromTag);
        return new OpeningEstimate(tag,
                robotFromTag.apply(TagOffsets.aimPointInTag(tag)),
                robotFromTag.translation,
                robotFromTag.zAxis(),
                areaPercent, timestampMs, captureMs);
    }

    /** T_camera_tag from the Limelight's camera-space tag pose, in inches. */
    public static Transform3d cameraFromTag(Pose3D pose) {
        Position p = pose.getPosition().toUnit(DistanceUnit.INCH);
        YawPitchRollAngles o = pose.getOrientation();
        return cameraFromTag(new Vec3(p.x, p.y, p.z),
                o.getRoll(AngleUnit.RADIANS), o.getPitch(AngleUnit.RADIANS), o.getYaw(AngleUnit.RADIANS));
    }

    /** Angles in radians: roll about camera x, pitch about camera y, yaw about camera z. */
    public static Transform3d cameraFromTag(Vec3 positionIn, double roll, double pitch, double yaw) {
        Transform3d rx = Transform3d.rotX(roll), ry = Transform3d.rotY(pitch), rz = Transform3d.rotZ(yaw);
        Transform3d rotation = ROTATION_Z_Y_X ? rz.then(ry).then(rx) : rx.then(ry).then(rz);
        switch (TAG_FRAME_FIX) {
            case FLIP_ABOUT_X: rotation = rotation.then(Transform3d.rotX(Math.PI)); break;
            case FLIP_ABOUT_Y: rotation = rotation.then(Transform3d.rotY(Math.PI)); break;
            default: break;
        }
        return Transform3d.translation(positionIn).then(rotation);
    }
}
