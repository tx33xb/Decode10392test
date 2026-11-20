package org.firstinspires.ftc.teamcode.vision;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Reads AprilTags from the Limelight 3A. Call {@link #update()} once per loop, then read
 * {@link #getStatus()} and {@link #getTags()}. Never throws or returns null after construction.
 *
 * This only reports what the camera sees; HIVE/CELL meaning and targeting math live elsewhere.
 */
public class LimelightVision {

    // Name in the Driver Station robot configuration.
    public static final String DEVICE_NAME = "limelight";

    // Limelight pipeline set up for AprilTags (36h11, 82.55 mm tag size, full 3D enabled).
    // Index 1 is what last season's code used for the AprilTag pipeline on this camera.
    // The test OpMode shows the running pipeline's type so this can be checked.
    public static final int DEFAULT_PIPELINE = 1;

    // How often the Control Hub asks the Limelight for new results.
    private static final int POLL_RATE_HZ = 100;

    // Results older than this (ms since the Control Hub received them) are ignored.
    public static final long MAX_STALENESS_MS = 100;

    public enum Status {
        /** {@link #start()} hasn't been called. */
        NOT_STARTED,
        /** Limelight isn't connected over USB/Ethernet. */
        DISCONNECTED,
        /** No result received yet, or the last one is older than {@link #MAX_STALENESS_MS}. */
        STALE,
        /** The Limelight is still running a different pipeline than the one asked for. */
        WRONG_PIPELINE,
        /** Fresh result, but no AprilTags in view. */
        NO_TAGS,
        /** Fresh result with at least one AprilTag. */
        OK
    }

    private final Limelight3A limelight;
    private int pipeline = DEFAULT_PIPELINE;
    private boolean started = false;

    private Status status = Status.NOT_STARTED;
    private List<TagObservation> tags = Collections.emptyList();
    private long stalenessMs = -1;
    private double latencyMs = 0.0;
    private int reportedPipeline = -1;
    private String pipelineType = "";
    private long lastFrameMs = 0;
    private boolean newFrame = false;

    public LimelightVision(HardwareMap hardwareMap) {
        limelight = hardwareMap.tryGet(Limelight3A.class, DEVICE_NAME);
        if (limelight == null) {
            throw new IllegalStateException("No Limelight 3A named \"" + DEVICE_NAME + "\" in the robot config");
        }
    }

    public void start() {
        limelight.setPollRateHz(POLL_RATE_HZ);
        limelight.pipelineSwitch(pipeline);
        limelight.start();
        started = true;
    }

    public void stop() {
        limelight.stop();
        started = false;
        status = Status.NOT_STARTED;
        tags = Collections.emptyList();
    }

    public void setPipeline(int index) {
        pipeline = index;
        if (started) limelight.pipelineSwitch(index);
    }

    /** Reads the latest Limelight result. Call once per loop. */
    public void update() {
        tags = Collections.emptyList();
        newFrame = false;

        if (!started) {
            status = Status.NOT_STARTED;
            return;
        }
        if (!limelight.isConnected()) {
            status = Status.DISCONNECTED;
            return;
        }

        // Before the first result arrives the SDK returns an empty result with a zero timestamp.
        LLResult result = limelight.getLatestResult();
        if (result == null || result.getControlHubTimeStamp() == 0) {
            stalenessMs = -1;
            status = Status.STALE;
            return;
        }

        stalenessMs = result.getStaleness();
        latencyMs = result.getCaptureLatency() + result.getTargetingLatency();
        reportedPipeline = result.getPipelineIndex();
        pipelineType = result.getPipelineType();

        // Wall-clock ms (System.currentTimeMillis) when the Control Hub received this frame.
        long frameMs = result.getControlHubTimeStamp();
        newFrame = frameMs != lastFrameMs;
        lastFrameMs = frameMs;

        if (stalenessMs > MAX_STALENESS_MS) {
            status = Status.STALE;
            return;
        }
        if (reportedPipeline != pipeline) {
            status = Status.WRONG_PIPELINE;
            return;
        }

        // isValid() is the Limelight's "has targets" flag.
        List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
        if (!result.isValid() || fiducials == null || fiducials.isEmpty()) {
            status = Status.NO_TAGS;
            return;
        }

        List<TagObservation> seen = new ArrayList<>(fiducials.size());
        for (LLResultTypes.FiducialResult fr : fiducials) {
            if (fr != null) seen.add(new TagObservation(fr, frameMs));
        }
        tags = Collections.unmodifiableList(seen);
        status = tags.isEmpty() ? Status.NO_TAGS : Status.OK;
    }

    public Status getStatus() {
        return status;
    }

    /** True only when the latest result is fresh, on the right pipeline, and has at least one tag. */
    public boolean hasTags() {
        return status == Status.OK;
    }

    /** Tags in the latest fresh result; empty unless {@link #hasTags()}. */
    public List<TagObservation> getTags() {
        return tags;
    }

    /** Whether the last {@link #update()} got a different frame than the one before it. */
    public boolean isNewFrame() {
        return newFrame;
    }

    /** ms since the Control Hub received the latest result, or -1 if none yet. */
    public long getStalenessMs() {
        return stalenessMs;
    }

    /** Camera capture + processing latency (ms) of the latest result. */
    public double getLatencyMs() {
        return latencyMs;
    }

    public int getPipeline() {
        return pipeline;
    }

    /** Pipeline index the Limelight reports it is running, or -1 if no result yet. */
    public int getReportedPipeline() {
        return reportedPipeline;
    }

    /** Pipeline type the Limelight reports, e.g. "pipe_fiducial" for AprilTags. */
    public String getPipelineType() {
        return pipelineType;
    }
}
