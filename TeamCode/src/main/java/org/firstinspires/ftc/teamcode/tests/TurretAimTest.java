package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.aiming.HiveLocalizer;
import org.firstinspires.ftc.teamcode.aiming.Turret;
import org.firstinspires.ftc.teamcode.aiming.TurretAim;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.vision.CameraMount;
import org.firstinspires.ftc.teamcode.vision.Cell;
import org.firstinspires.ftc.teamcode.vision.HiveTargeting;
import org.firstinspires.ftc.teamcode.vision.LimelightStream;
import org.firstinspires.ftc.teamcode.vision.TargetData;
import org.firstinspires.ftc.teamcode.vision.Vec3;

/**
 * Drift fix + turret auto-aim test. Drives nothing and never runs the shooter: push the robot around by hand.
 *
 * Turret at its start angle (Turret.START_DEG, normally straight forward) and robot still when INIT is pressed.
 *
 * A: turret aiming on / off (off = turret floats; turn it by hand to measure Turret.TICKS_PER_DEG and the limits)
 * X: alliance (any / RED / BLUE)
 * B: forget the learned map and the drift fix
 *
 * Map building and the drift fix already run during INIT (only the turret waits for START), so a CELL can be
 * placed while watching the Limelight's video: press INIT, then on the Driver Hub open the menu and choose
 * Camera Stream (the Driver Hub only shows it during INIT).
 */
@TeleOp(name = "Test: Turret Aim + Drift Fix", group = "Test")
public class TurretAimTest extends OpMode {

    private GoBildaPinpointDriver pinpoint;
    private HiveTargeting targeting;
    private LimelightStream stream;
    private Turret turret;
    private final HiveLocalizer localizer = new HiveLocalizer();
    private TurretAim aim = new TurretAim(null);
    private Cell.Alliance alliance = null;
    private boolean aiming = false;
    private boolean lastA = false, lastB = false, lastX = false;

    @Override
    public void init() {
        String pinpointName = Constants.localizerConfig.name.get();
        pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, pinpointName);
        if (pinpoint == null) {
            throw new IllegalStateException("No goBILDA Pinpoint named \"" + pinpointName + "\" in the robot config");
        }
        // Same setup Pedro's PinpointLocalizer does.
        pinpoint.setOffsets(Constants.localizerConfig.xPodOffset.get(), Constants.localizerConfig.yPodOffset.get(),
                Constants.localizerConfig.offsetUnits.get());
        pinpoint.setEncoderResolution(Constants.localizerConfig.podType.get());
        pinpoint.setEncoderDirections(Constants.localizerConfig.xPodDirection.get(),
                Constants.localizerConfig.yPodDirection.get());
        pinpoint.resetPosAndIMU(); // robot must sit still for a moment after init

        turret = new Turret(hardwareMap);
        targeting = new HiveTargeting(hardwareMap);
        targeting.getTracker().setTurretAngleSource(localizer::turretAngleAt);
        targeting.start();
        stream = new LimelightStream(hardwareMap);
    }

    @Override
    public void init_loop() {
        step(false);
    }

    @Override
    public void loop() {
        step(true);
    }

    @Override
    public void stop() {
        turret.release();
        targeting.stop();
        stream.stop();
    }

    private void step(boolean started) {
        if (gamepad1.a && !lastA) aiming = !aiming;
        if (gamepad1.b && !lastB) localizer.reset();
        if (gamepad1.x && !lastX) {
            alliance = alliance == null ? Cell.Alliance.RED : alliance == Cell.Alliance.RED ? Cell.Alliance.BLUE : null;
            targeting.setAlliance(alliance);
            aim = new TurretAim(alliance);
        }
        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastX = gamepad1.x;

        // Order matters: pose + turret angle first, so the tracker can look up the turret angle for each frame.
        pinpoint.update();
        long now = System.currentTimeMillis();
        localizer.addPose(now, pinpoint.getPosX(DistanceUnit.INCH), pinpoint.getPosY(DistanceUnit.INCH),
                pinpoint.getHeading(AngleUnit.RADIANS), turret.getAngleRad());
        targeting.update();
        localizer.update(targeting.getTracker().getLastEstimates());
        TargetData target = targeting.getTarget();
        aim.update(localizer, target);

        if (started && aiming && Turret.isConfigured()) {
            if (aim.hasAim()) turret.aimAt(aim.getAngleDeg()); // otherwise it holds where it was sent last
        } else {
            turret.release();
        }

        if (!CameraMount.MEASURED) telemetry.addLine("!! CameraMount not measured: positions are wrong !!");
        if (!Turret.isConfigured()) {
            telemetry.addLine("!! Turret not measured: it won't move. Turn it by hand and read the ticks !!");
        }
        telemetry.addData("Turret", "%d ticks  %.1f°  %s", turret.getTicks(), turret.getAngleDeg(),
                !aiming ? "free (A to aim)" : !started ? "aims after START" : turret.isHolding()
                        ? String.format("→ %.1f°%s%s", turret.getTargetDeg(), turret.isOnTarget() ? "  on target" : "",
                        turret.isTargetClipped() ? "  OUT OF RANGE" : "") : "free");
        telemetry.addData("Aim", aim.hasAim() ? String.format("%s  %s  %.1f°  %.0f in", aim.getSource(),
                aim.getCell(), aim.getAngleDeg(), aim.getDistanceIn()) : "nothing to aim at");
        telemetry.addData("Alliance (X)", alliance == null ? "any" : alliance);
        telemetry.addData("Camera", "%s, %d tags, target %s", targeting.getVision().getStatus(),
                targeting.getVision().getTags().size(), target.status);
        if (!started) {
            telemetry.addData("Video", "%s  (Driver Hub menu, Camera Stream, during INIT)",
                    stream.isConnected() ? "streaming" : "connecting to " + stream.getUrl());
        }
        telemetry.addLine();

        HiveLocalizer.Pose p = localizer.pose();
        telemetry.addData("Odometry", "%.1f, %.1f in  %.1f°", pinpoint.getPosX(DistanceUnit.INCH),
                pinpoint.getPosY(DistanceUnit.INCH), pinpoint.getHeading(AngleUnit.DEGREES));
        telemetry.addData("Drift fix", "%+.1f, %+.1f in  (used %d, ignored %d)", localizer.getOffsetX(),
                localizer.getOffsetY(), localizer.getAccepted(), localizer.getRejected());
        telemetry.addData("Fixed pose", "%.1f, %.1f in", p.x, p.y);
        telemetry.addData("Last frame", localizer.getLastNote());
        for (Cell c : Cell.values()) {
            Vec3 pos = localizer.cellPosition(c);
            double progress = localizer.learnProgress(c);
            if (pos != null) telemetry.addData("Map " + c, "%.1f, %.1f in (height %.1f)", pos.x, pos.y, pos.z);
            else if (progress > 0) telemetry.addData("Map " + c, "placing %.0f%%", 100 * progress);
        }
        if (localizer.getMap().isEmpty()) {
            telemetry.addLine("Map empty: hold the robot still in view of a CELL (2+ tags, within "
                    + (int) HiveLocalizer.LEARN_MAX_RANGE_IN + " in) to place it");
        }
        telemetry.update();
    }
}
