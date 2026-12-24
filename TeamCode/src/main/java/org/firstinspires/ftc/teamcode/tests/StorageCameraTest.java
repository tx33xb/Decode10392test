package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.vision.StorageCamera;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;

import java.util.List;

/**
 * Storage camera test: shows how many POLLEN / NECTAR the storage camera counts and whether the intake would be
 * locked. Drives nothing and never runs the intake.
 *
 * To see the camera image: press INIT, then on the Driver Hub open the menu and choose Camera Stream.
 * Counted blobs are outlined.
 */
@TeleOp(name = "Test: Storage Camera", group = "Test")
public class StorageCameraTest extends OpMode {

    private StorageCamera camera;

    @Override
    public void init() {
        camera = new StorageCamera(hardwareMap);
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
        camera.update();

        if (camera.getStatus() == StorageCamera.Status.MISSING) {
            telemetry.addLine("!! No webcam named \"" + StorageCamera.DEVICE_NAME + "\" in the robot config !!");
        }
        telemetry.addData("Camera", "%s, %.0f fps", camera.getStatus(), camera.getFps());
        telemetry.addData("Zoom", camera.getZoomInfo());
        telemetry.addData("In view", "%d  (pollen %d, red nectar %d, blue nectar %d)", camera.getCount(),
                camera.getPollenCount(), camera.getRedNectarCount(), camera.getBlueNectarCount());
        telemetry.addData("Intake", camera.isFull()
                ? "LOCKED (" + StorageCamera.FULL_COUNT + "+ in view)" : "free");

        // Each counted blob's size, so MIN/MAX_BLOB_AREA can be tuned: one piece should be one line here.
        telemetry.addLine();
        addBlobs("yellow", camera.getYellowBlobs());
        addBlobs("red", camera.getRedBlobs());
        addBlobs("blue", camera.getBlueBlobs());
        telemetry.update();
    }

    private void addBlobs(String color, List<ColorBlobLocatorProcessor.Blob> blobs) {
        for (ColorBlobLocatorProcessor.Blob b : blobs) {
            telemetry.addData("  " + color, "area %d  at %.0f, %.0f  circularity %.2f", b.getContourArea(),
                    b.getBoxFit().center.x, b.getBoxFit().center.y, b.getCircularity());
        }
    }

    @Override
    public void stop() {
        if (camera != null) camera.close();
    }
}
