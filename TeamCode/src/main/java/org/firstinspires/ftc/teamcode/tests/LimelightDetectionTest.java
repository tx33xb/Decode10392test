package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.vision.HiveTag;
import org.firstinspires.ftc.teamcode.vision.LimelightStream;
import org.firstinspires.ftc.teamcode.vision.LimelightVision;
import org.firstinspires.ftc.teamcode.vision.TagObservation;

/**
 * Phase 1 test: shows every AprilTag the Limelight sees. Drives nothing.
 *
 * Dpad up / down: switch Limelight pipeline (to find the AprilTag one; it reports type "pipe_fiducial").
 *
 * Runs during INIT too, so the Limelight's video can be watched next to the numbers: press INIT, then on the
 * Driver Hub open the menu and choose Camera Stream (the Driver Hub only shows it during INIT).
 */
@TeleOp(name = "Test: Limelight Detection", group = "Test")
public class LimelightDetectionTest extends OpMode {

    private LimelightVision vision;
    private LimelightStream stream;
    private boolean lastUp = false, lastDown = false;

    @Override
    public void init() {
        vision = new LimelightVision(hardwareMap);
        vision.start();
        stream = new LimelightStream(hardwareMap);
    }

    @Override
    public void init_loop() {
        show();
    }

    @Override
    public void loop() {
        show();
    }

    private void show() {
        if (gamepad1.dpad_up && !lastUp) vision.setPipeline(Math.min(vision.getPipeline() + 1, 9));
        if (gamepad1.dpad_down && !lastDown) vision.setPipeline(Math.max(vision.getPipeline() - 1, 0));
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;

        vision.update();

        telemetry.addData("Status", vision.getStatus());
        telemetry.addData("Video", "%s  (Driver Hub menu, Camera Stream, during INIT)",
                stream.isConnected() ? "streaming" : "connecting to " + stream.getUrl());
        telemetry.addData("Valid", vision.hasTags());
        telemetry.addData("Pipeline", "asked %d, running %d (%s)",
                vision.getPipeline(), vision.getReportedPipeline(), vision.getPipelineType());
        telemetry.addData("Staleness / latency", "%d ms / %.0f ms", vision.getStalenessMs(), vision.getLatencyMs());
        telemetry.addData("Tags", vision.getTags().size());

        for (TagObservation tag : vision.getTags()) {
            HiveTag hive = HiveTag.fromId(tag.id);
            telemetry.addLine();
            telemetry.addData("ID " + tag.id, hive == null ? "not a HIVE tag"
                    : String.format("%s HIVE, CELL %s, slot %d", hive.cell.hive(), hive.cell, hive.slot));
            telemetry.addData("  tx / ty", "%.1f° / %.1f°  (area %.2f%%)", tag.txDeg, tag.tyDeg, tag.areaPercent);
            telemetry.addData("  cam space", formatPose(tag.targetPoseCameraSpace));
            telemetry.addData("  robot space", formatPose(tag.targetPoseRobotSpace));
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        if (stream != null) stream.stop();
        if (vision != null) vision.stop();
    }

    /** Raw Limelight axes, converted to inches; angles as reported (degrees). */
    private static String formatPose(Pose3D pose) {
        if (pose == null) return "no pose";
        Position p = pose.getPosition().toUnit(DistanceUnit.INCH);
        YawPitchRollAngles o = pose.getOrientation();
        return String.format("x %.1f  y %.1f  z %.1f in | yaw %.1f  pitch %.1f  roll %.1f",
                p.x, p.y, p.z,
                o.getYaw(AngleUnit.DEGREES), o.getPitch(AngleUnit.DEGREES), o.getRoll(AngleUnit.DEGREES));
    }
}
