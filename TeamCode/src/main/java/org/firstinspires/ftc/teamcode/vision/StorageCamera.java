package org.firstinspires.ftc.teamcode.vision;

import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.PtzControl;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorRange;
import org.firstinspires.ftc.vision.opencv.ImageRegion;

import java.util.Collections;
import java.util.List;

/**
 * Camera one: the wide-angle Logitech webcam looking into the robot's storage. Counts POLLEN (yellow) and
 * NECTAR (red and blue) in view with OpenCV color blobs, and reports the storage as full once
 * {@link #FULL_COUNT} or more are seen. Commands no motors.
 * <pre>
 *     StorageCamera cam = new StorageCamera(hardwareMap);   // init (camera starts streaming)
 *     cam.update();                                         // every loop
 *     if (cam.isFull()) ...                                 // FULL_COUNT or more pieces in view
 *     cam.close();                                          // stop
 * </pre>
 * If the webcam is missing from the robot config or not streaming, the count is 0 and {@link #isFull()} is
 * false, so the robot still works without it (the intake just never locks).
 *
 * While an OpMode using it is in INIT, the Driver Hub can show the camera image (menu, Camera Stream) with
 * every counted blob outlined.
 */
public class StorageCamera {

    public enum Status { MISSING, STARTING, OK }

    // Name must match the webcam in the active robot configuration.
    public static final String DEVICE_NAME = "Webcam 1";

    // Pieces in view that count as full.
    public static int FULL_COUNT = 4;

    // Camera resolution. Lower = faster but small/far pieces may be missed.
    public static final Size RESOLUTION = new Size(640, 480);

    // Blob size limits (pixels at RESOLUTION). Smaller blobs are noise (glare, wires, specks); bigger ones are
    // not a single piece (e.g. a red/blue part of the robot itself). Tune with Test: Storage Camera.
    public static int MIN_BLOB_AREA = 400;
    public static int MAX_BLOB_AREA = 50000;

    // Image cleanup before blobs are found. Blur smooths noise; erode shrinks blobs (separates pieces that
    // touch); dilate grows them back. Raise ERODE_SIZE if two touching pieces are counted as one.
    public static int BLUR_SIZE   = 5;
    public static int ERODE_SIZE  = 5;
    public static int DILATE_SIZE = 3;

    // The count must stay at/above FULL_COUNT this long before locking, and below it this long before unlocking,
    // so one bad frame (a piece moving past, glare) doesn't flicker the lock.
    public static long LOCK_CONFIRM_MS   = 150;
    public static long UNLOCK_CONFIRM_MS = 300;

    private final VisionPortal portal; // null if the webcam isn't in the config
    private final ColorBlobLocatorProcessor yellow, red, blue;

    private List<ColorBlobLocatorProcessor.Blob> yellowBlobs = Collections.emptyList();
    private List<ColorBlobLocatorProcessor.Blob> redBlobs    = Collections.emptyList();
    private List<ColorBlobLocatorProcessor.Blob> blueBlobs   = Collections.emptyList();
    private Status status;
    private boolean full = false;
    private long pendingSinceMs = 0; // when the count first disagreed with `full`; 0 = it agrees
    private String zoomInfo = "not checked yet";
    private boolean zoomChecked = false;

    public StorageCamera(HardwareMap hardwareMap) {
        yellow = blobProcessor(ColorRange.YELLOW);
        red    = blobProcessor(ColorRange.RED);
        blue   = blobProcessor(ColorRange.BLUE);

        WebcamName webcam = hardwareMap.tryGet(WebcamName.class, DEVICE_NAME);
        if (webcam == null) {
            portal = null;
            status = Status.MISSING;
            return;
        }
        portal = new VisionPortal.Builder()
                .setCamera(webcam)
                .setCameraResolution(RESOLUTION)
                .addProcessors(yellow, red, blue)
                .build();
        status = Status.STARTING;
    }

    /** Reads the latest blobs. Call once per loop. */
    public void update() {
        if (portal == null) return;
        if (portal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            status = Status.STARTING;
            yellowBlobs = redBlobs = blueBlobs = Collections.emptyList();
            full = false;
            pendingSinceMs = 0;
            return;
        }
        status = Status.OK;
        if (!zoomChecked) zoomAllTheWayOut();
        yellowBlobs = yellow.getBlobs();
        redBlobs    = red.getBlobs();
        blueBlobs   = blue.getBlobs();

        boolean countFull = getCount() >= FULL_COUNT;
        long now = System.currentTimeMillis();
        if (countFull == full) {
            pendingSinceMs = 0;
        } else if (pendingSinceMs == 0) {
            pendingSinceMs = now;
        } else if (now - pendingSinceMs >= (countFull ? LOCK_CONFIRM_MS : UNLOCK_CONFIRM_MS)) {
            full = countFull;
            pendingSinceMs = 0;
        }
    }

    /** True once FULL_COUNT or more pieces have been in view for LOCK_CONFIRM_MS. */
    public boolean isFull() {
        return full;
    }

    /** Pieces in view this frame (POLLEN + NECTAR). */
    public int getCount() {
        return yellowBlobs.size() + redBlobs.size() + blueBlobs.size();
    }

    public int getPollenCount() {
        return yellowBlobs.size();
    }

    public int getRedNectarCount() {
        return redBlobs.size();
    }

    public int getBlueNectarCount() {
        return blueBlobs.size();
    }

    public List<ColorBlobLocatorProcessor.Blob> getYellowBlobs() {
        return yellowBlobs;
    }

    public List<ColorBlobLocatorProcessor.Blob> getRedBlobs() {
        return redBlobs;
    }

    public List<ColorBlobLocatorProcessor.Blob> getBlueBlobs() {
        return blueBlobs;
    }

    /**
     * Webcams can keep a digital zoom setting from another app, which crops the view. Sets it to the widest the
     * camera allows, once, after it starts streaming. Can't widen past the lens itself.
     */
    private void zoomAllTheWayOut() {
        zoomChecked = true;
        try {
            PtzControl ptz = portal.getCameraControl(PtzControl.class);
            if (ptz == null) {
                zoomInfo = "camera has no zoom control";
                return;
            }
            int before = ptz.getZoom();
            int min = ptz.getMinZoom();
            if (before != min) ptz.setZoom(min);
            zoomInfo = before == min ? "already widest (" + min + ")" : "was " + before + ", set to widest " + min;
        } catch (RuntimeException e) {
            zoomInfo = "camera has no zoom control";
        }
    }

    /** What happened to the webcam's digital zoom (see zoomAllTheWayOut). */
    public String getZoomInfo() {
        return zoomInfo;
    }

    public Status getStatus() {
        return status;
    }

    public float getFps() {
        return portal == null ? 0f : portal.getFps();
    }

    public void close() {
        if (portal != null) portal.close();
    }

    private static ColorBlobLocatorProcessor blobProcessor(ColorRange range) {
        ColorBlobLocatorProcessor processor = new ColorBlobLocatorProcessor.Builder()
                .setTargetColorRange(range)
                .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
                .setRoi(ImageRegion.entireFrame())
                .setDrawContours(true)
                .setBlurSize(BLUR_SIZE)
                .setErodeSize(ERODE_SIZE)
                .setDilateSize(DILATE_SIZE)
                .build();
        processor.addFilter(new ColorBlobLocatorProcessor.BlobFilter(
                ColorBlobLocatorProcessor.BlobCriteria.BY_CONTOUR_AREA, MIN_BLOB_AREA, MAX_BLOB_AREA));
        return processor;
    }
}
