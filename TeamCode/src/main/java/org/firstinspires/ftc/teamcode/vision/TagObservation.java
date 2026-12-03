package org.firstinspires.ftc.teamcode.vision;

import com.qualcomm.hardware.limelightvision.LLResultTypes;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

/**
 * One AprilTag seen in one Limelight frame, copied out of the raw {@link LLResultTypes.FiducialResult}
 * so nothing else has to touch Limelight types.
 *
 * Poses are exactly what the Limelight reports (meters and degrees, Limelight axis conventions);
 * no camera-mount correction is applied here.
 */
public class TagObservation {

    public final int id;
    /** Horizontal / vertical angle from the crosshair to the tag center (degrees). */
    public final double txDeg, tyDeg;
    /** Tag area as a percentage of the image. */
    public final double areaPercent;
    /** Tag pose relative to the camera, or null when the Limelight sent no usable 3D pose. */
    public final Pose3D targetPoseCameraSpace;
    /** Tag pose relative to the robot using the camera pose set in the Limelight web UI, or null. */
    public final Pose3D targetPoseRobotSpace;
    /** Control Hub wall-clock time (ms, System.currentTimeMillis) the frame containing this tag was received. */
    public final long timestampMs;
    /**
     * Same clock, when the picture was taken: {@link #timestampMs} minus the Limelight's capture + processing
     * latency. Robot pose and turret angle are looked up at this time, since both may have moved since.
     */
    public final long captureMs;

    TagObservation(LLResultTypes.FiducialResult fr, long timestampMs, long captureMs) {
        this(fr.getFiducialId(), fr.getTargetXDegrees(), fr.getTargetYDegrees(), fr.getTargetArea(),
                fr.getTargetPoseCameraSpace(), fr.getTargetPoseRobotSpace(), timestampMs, captureMs);
    }

    /** From raw values, e.g. to replay or simulate detections. */
    public TagObservation(int id, double txDeg, double tyDeg, double areaPercent,
                          Pose3D targetPoseCameraSpace, Pose3D targetPoseRobotSpace, long timestampMs) {
        this(id, txDeg, tyDeg, areaPercent, targetPoseCameraSpace, targetPoseRobotSpace, timestampMs, timestampMs);
    }

    public TagObservation(int id, double txDeg, double tyDeg, double areaPercent,
                          Pose3D targetPoseCameraSpace, Pose3D targetPoseRobotSpace, long timestampMs,
                          long captureMs) {
        this.id = id;
        this.txDeg = txDeg;
        this.tyDeg = tyDeg;
        this.areaPercent = areaPercent;
        this.targetPoseCameraSpace = usablePose(targetPoseCameraSpace);
        this.targetPoseRobotSpace = usablePose(targetPoseRobotSpace);
        this.timestampMs = timestampMs;
        this.captureMs = captureMs;
    }

    public boolean hasPose() {
        return targetPoseCameraSpace != null;
    }

    /**
     * The SDK fills a missing or short pose array with all zeros, which is indistinguishable from a real pose
     * except that a tag can never sit exactly at the camera lens. Treat that as "no pose".
     */
    private static Pose3D usablePose(Pose3D pose) {
        if (pose == null) return null;
        Position p = pose.getPosition();
        YawPitchRollAngles o = pose.getOrientation();
        if (p == null || o == null) return null;
        if (p.x == 0.0 && p.y == 0.0 && p.z == 0.0) return null;
        if (!isFinite(p.x) || !isFinite(p.y) || !isFinite(p.z)) return null;
        return pose;
    }

    private static boolean isFinite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }
}
