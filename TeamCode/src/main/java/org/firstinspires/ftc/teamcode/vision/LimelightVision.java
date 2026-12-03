package org.firstinspires.ftc.teamcode.vision;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * Reads AprilTags from the Limelight 3A. Call {@link #update()} once per loop, then read
 * {@link #getStatus()} and {@link #getTags()}. Never throws or returns null after construction.
 *
 * This only reports what the camera sees; HIVE/CELL meaning and targeting math live elsewhere.
 *
 * Python SnapScript pipelines (written on the Limelight itself) are supported as a plain value bridge:
 * {@link #setPythonInputs} sends numbers to the script (its llrobot array) and {@link #getPythonOutput} returns the
 * numbers the script returned (its llpython array). What those numbers mean is up to the script.
 */
public class LimelightVision {

    // Name in the Driver Station robot configuration.
    public static final String DEVICE_NAME = "limelight";

    // Limelight pipeline set up for AprilTags (36h11, 82.55 mm tag size, full 3D enabled).
    // Index 0 ("HIVE AprilTags"): the pipeline the Limelight starts in, so its web page shows these settings.
    // The test OpMode shows the running pipeline's type so this can be checked.
    public static final int DEFAULT_PIPELINE = 0;
    // Copies of the default pipeline with only one alliance's HIVE tags in the ID filter (red 30-37, blue 38-45).
    // Keep both at DEFAULT_PIPELINE: the drift fix uses the other alliance's HIVE as a landmark too, and the
    // turret already ignores the other alliance's CELLS in code.
    public static final int RED_PIPELINE = DEFAULT_PIPELINE;
    public static final int BLUE_PIPELINE = DEFAULT_PIPELINE;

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

    // Python SnapScript bridge.
    private static final int PYTHON_ARRAY_SIZE = 32;
    private double[] pythonInputs = null; // what the script should get; null = nothing set
    private double[] sentInputs = null;   // what it last got
    private double[] pythonOutput = new double[PYTHON_ARRAY_SIZE];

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
        sentInputs = null;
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
        sentInputs = null;
    }

    /**
     * Numbers for a Python SnapScript (its llrobot array, up to 32). Sent on the next {@link #update()}, and only
     * when they changed, since each send is a network request.
     */
    public void setPythonInputs(double... inputs) {
        pythonInputs = Arrays.copyOf(inputs, Math.min(inputs.length, PYTHON_ARRAY_SIZE));
    }

    /** Reads the latest Limelight result. Call once per loop. */
    public void update() {
        tags = Collections.emptyList();
        newFrame = false;
        Arrays.fill(pythonOutput, 0.0);

        if (!started) {
            status = Status.NOT_STARTED;
            return;
        }
        if (!limelight.isConnected()) {
            status = Status.DISCONNECTED;
            return;
        }
        if (pythonInputs != null && pythonInputs.length > 0 && !Arrays.equals(pythonInputs, sentInputs)
                && limelight.updatePythonInputs(pythonInputs)) {
            sentInputs = pythonInputs;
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

        // A Python pipeline's numbers (all zeros on other pipeline types). A Python pipeline reports no fiducials,
        // so its status below is NO_TAGS unless the script's numbers are used instead.
        pythonOutput = result.getPythonOutput();

        // isValid() is the Limelight's "has targets" flag.
        List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
        if (!result.isValid() || fiducials == null || fiducials.isEmpty()) {
            status = Status.NO_TAGS;
            return;
        }

        long captureMs = frameMs - Math.round(latencyMs);
        List<TagObservation> seen = new ArrayList<>(fiducials.size());
        for (LLResultTypes.FiducialResult fr : fiducials) {
            if (fr != null) seen.add(new TagObservation(fr, frameMs, captureMs));
        }
        tags = Collections.unmodifiableList(seen);
        status = tags.isEmpty() ? Status.NO_TAGS : Status.OK;
    }

    /**
     * The numbers the running Python SnapScript returned (its llpython array, always 32 long) from the latest fresh
     * frame on the requested pipeline; all zeros otherwise.
     */
    public double[] getPythonOutput() {
        return pythonOutput;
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
