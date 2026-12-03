package org.firstinspires.ftc.teamcode.vision;

import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Limelight + tracker in one object. Typical use:
 * <pre>
 *     HiveTargeting targeting = new HiveTargeting(hardwareMap);   // init
 *     targeting.setAlliance(Cell.Alliance.RED);                   // optional
 *     targeting.start();                                          // start
 *     targeting.update();                                         // every loop
 *     TargetData t = targeting.getTarget();
 *     targeting.stop();                                           // stop
 * </pre>
 * Commands no motors.
 */
public class HiveTargeting implements TargetProvider {

    private final LimelightVision vision;
    private final TargetTracker tracker = new TargetTracker();

    public HiveTargeting(HardwareMap hardwareMap) {
        vision = new LimelightVision(hardwareMap);
    }

    public void start() {
        vision.start();
    }

    public void stop() {
        vision.stop();
        tracker.reset();
    }

    public void update() {
        vision.update();
        tracker.update(vision);
    }

    /** Also switches the Limelight to that alliance's pipeline, so the other alliance's tags are never detected. */
    public void setAlliance(Cell.Alliance alliance) {
        tracker.setAlliance(alliance);
        if (alliance == Cell.Alliance.RED) vision.setPipeline(LimelightVision.RED_PIPELINE);
        else if (alliance == Cell.Alliance.BLUE) vision.setPipeline(LimelightVision.BLUE_PIPELINE);
        else vision.setPipeline(LimelightVision.DEFAULT_PIPELINE);
    }

    public void setCell(Cell cell) {
        tracker.setCell(cell);
    }

    @Override
    public TargetData getTarget() {
        return tracker.getTarget();
    }

    public LimelightVision getVision() {
        return vision;
    }

    public TargetTracker getTracker() {
        return tracker;
    }
}
