package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.shooting.GamePiece;
import org.firstinspires.ftc.teamcode.shooting.ShotSelector;
import org.firstinspires.ftc.teamcode.vision.CameraMount;
import org.firstinspires.ftc.teamcode.vision.Cell;
import org.firstinspires.ftc.teamcode.vision.HiveTargeting;
import org.firstinspires.ftc.teamcode.vision.LimelightStream;
import org.firstinspires.ftc.teamcode.vision.LimelightVision;
import org.firstinspires.ftc.teamcode.vision.TargetData;
import org.firstinspires.ftc.teamcode.vision.TargetSolver;
import org.firstinspires.ftc.teamcode.vision.Vec3;

/**
 * Phases 3-6 test: shows the robot-relative HIVE target, every tag's own estimate, and the shot the calibration
 * tables would suggest. Drives nothing and never runs the shooter.
 *
 * X: alliance filter (any / RED / BLUE)
 * Y: game piece for the shot suggestion (POLLEN / NECTAR)
 *
 * Runs during INIT too, so the Limelight's video can be watched next to the numbers: press INIT, then on the
 * Driver Hub open the menu and choose Camera Stream (the Driver Hub only shows it during INIT).
 */
@TeleOp(name = "Test: HIVE Targeting", group = "Test")
public class HiveTargetingTest extends OpMode {

    private HiveTargeting targeting;
    private LimelightStream stream;
    private Cell.Alliance alliance = null;
    private GamePiece piece = GamePiece.POLLEN;
    private boolean lastX = false, lastY = false;

    @Override
    public void init() {
        targeting = new HiveTargeting(hardwareMap);
        targeting.start();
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
        if (gamepad1.x && !lastX) {
            alliance = alliance == null ? Cell.Alliance.RED : alliance == Cell.Alliance.RED ? Cell.Alliance.BLUE : null;
            targeting.setAlliance(alliance);
        }
        if (gamepad1.y && !lastY) piece = piece == GamePiece.POLLEN ? GamePiece.NECTAR : GamePiece.POLLEN;
        lastX = gamepad1.x;
        lastY = gamepad1.y;

        targeting.update();
        LimelightVision vision = targeting.getVision();
        TargetData t = targeting.getTarget();

        if (!CameraMount.MEASURED) telemetry.addLine("!! CameraMount not measured: positions are wrong !!");
        telemetry.addData("Camera", "%s, %d tags, %d ms old", vision.getStatus(), vision.getTags().size(),
                vision.getStalenessMs());
        telemetry.addData("Video", "%s  (Driver Hub menu, Camera Stream, during INIT)",
                stream.isConnected() ? "streaming" : "connecting to " + stream.getUrl());
        telemetry.addData("Alliance filter (X)", alliance == null ? "any" : alliance);
        telemetry.addLine();
        telemetry.addData("Target", "%s %s  conf %.2f  (%d tags, %d ms)",
                t.status, t.cell == null ? "" : t.cell, t.confidence, t.tagCount, t.ageMs);
        if (t.status != TargetData.Status.NONE) {
            telemetry.addData("Robot X / Y / Z", "%.1f / %.1f / %.1f in", t.position.x, t.position.y, t.position.z);
            telemetry.addData("Horiz dist", "%.1f in", t.horizontalDistance);
            telemetry.addData("3D dist", "%.1f in", t.distance3d);
            telemetry.addData("Height above aim origin", "%.1f in", t.heightAboveAimOrigin);
            telemetry.addData("Horiz angle", "%.1f° (+ = left)", t.horizontalAngleDeg);
            telemetry.addData("Vert angle", "%.1f°", t.verticalAngleDeg);
        }
        telemetry.addData("Shot (Y: " + piece + ")", ShotSelector.recommend(t, piece));

        // Each tag's own estimate of its opening: tags from one CELL should agree within an inch or two.
        // "up" is how far the tag's z axis points up (1.0 = tag level, facing the floor).
        telemetry.addLine();
        telemetry.addData("Cluster spread", "%.1f in", targeting.getTracker().getLastSpreadIn());
        for (TargetSolver.OpeningEstimate e : targeting.getTracker().getLastEstimates()) {
            Vec3 p = e.aimPointRobot;
            telemetry.addData("  tag " + e.tag.id, "opening %.1f, %.1f, %.1f  up %.2f", p.x, p.y, p.z, e.tagZAxisRobot.z);
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        if (stream != null) stream.stop();
        if (targeting != null) targeting.stop();
    }
}
