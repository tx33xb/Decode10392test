package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.aiming.AutoHandoff;
import org.firstinspires.ftc.teamcode.aiming.FieldAim;
import org.firstinspires.ftc.teamcode.aiming.Turret;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.shooting.Flywheels;
import org.firstinspires.ftc.teamcode.vision.Cell;
import org.firstinspires.ftc.teamcode.vision.StorageCamera;

import java.util.Locale;

/**
 * Shoot the preload, then park. {@link RedShootAndParkAuto} and {@link BlueShootAndParkAuto} pick the alliance;
 * every pose here is written for RED and mirrored across the field for BLUE.
 *
 * Start: back against your alliance wall, centered on your HIVE and facing it, turret straight forward, flywheels
 * stopped. Then: drive forward {@link #FORWARD_IN}, spin the flywheels while the turret aims at the CELL, feed with
 * the intake until the storage is empty (or {@link #SHOOT_TIMEOUT_S}), then drive to the LOADING ZONE.
 *
 * Field frame (same as the teleop's FieldAim, inches, heading radians counter-clockwise): seen from the audience,
 * origin at the red-wall / audience corner, +x toward the blue wall, +y away from the audience.
 */
public abstract class ShootAndParkAuto extends OpMode {

    // ---------- Poses (RED; BLUE is mirrored) ----------

    /** Robot center at INIT: back against the red wall (half the robot's 18 in length), level with the HIVE. */
    public static double START_X = 9.0, START_Y = 72.0, START_HEADING_DEG = 0.0;
    /** How far forward from the start to shoot (in). */
    public static double FORWARD_IN = 6.0;
    /**
     * LOADING ZONE (robot center) to park in. NaN = not set yet: the auto stops after shooting and says so.
     * Fill in from the competition manual's field figure (RED side; BLUE is mirrored).
     */
    public static double PARK_X = Double.NaN, PARK_Y = Double.NaN, PARK_HEADING_DEG = 0.0;

    // ---------- Shooting ----------

    /** Flywheel speed for this shot. Placeholder (last season's close shot) until it's tuned. */
    public static double SHOOT_RPM = 3000.0;
    /** Intake power while feeding (the teleop's intake power). */
    public static double FEED_POWER = 0.9;
    /** Storage seen empty this long (s) = all balls shot. */
    public static double EMPTY_CONFIRM_S = 0.75;
    /** Stop shooting after this long (s) anyway, e.g. a ball stuck or the camera not working. */
    public static double SHOOT_TIMEOUT_S = 8.0;
    /** Leave for the park by this match time (s) whatever is left, so parking finishes inside the 30 s. */
    public static double LEAVE_BY_S = 24.0;

    private static final String INTAKE_NAME = "intake";

    private enum Step { DRIVE_TO_SHOOT, SHOOT, PARK, DONE }

    private Follower follower;
    private Turret turret;
    private Flywheels flywheels;
    private DcMotor intake;
    private StorageCamera storage;
    private FieldAim aim;

    private Step step = Step.DRIVE_TO_SHOOT;
    private Pose start, shootPose, parkPose;
    private final ElapsedTime matchTime = new ElapsedTime();
    private final ElapsedTime stepTime = new ElapsedTime();
    private final ElapsedTime emptyFor = new ElapsedTime();
    private String note = "";

    /** Alliance this auto plays for. */
    protected abstract Cell.Alliance alliance();

    @Override
    public void init() {
        start = pose(START_X, START_Y, START_HEADING_DEG);
        double h = Math.toRadians(START_HEADING_DEG);
        shootPose = pose(START_X + FORWARD_IN * Math.cos(h), START_Y + FORWARD_IN * Math.sin(h), START_HEADING_DEG);
        parkPose = Double.isNaN(PARK_X) || Double.isNaN(PARK_Y) ? null : pose(PARK_X, PARK_Y, PARK_HEADING_DEG);

        follower = Constants.create(hardwareMap);
        follower.setPose(start);

        turret = new Turret(hardwareMap); // turret must point straight forward now
        flywheels = new Flywheels(hardwareMap);
        flywheels.setTargetRpm(SHOOT_RPM);
        intake = hardwareMap.get(DcMotor.class, INTAKE_NAME);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        storage = new StorageCamera(hardwareMap);

        aim = new FieldAim(alliance());
        aim.useFieldPoseAsOdometry(); // the follower already gives the field pose
    }

    @Override
    public void init_loop() {
        follower.update();
        storage.update();
        telemetry.addData("Alliance", alliance());
        telemetry.addData("Start", "%s: back on the alliance wall, facing the HIVE, turret forward", fmt(start));
        telemetry.addData("Park", parkPose == null ? "NOT SET: will stop after shooting" : fmt(parkPose));
        telemetry.addData("Shoot", "%.0f RPM, storage %d (camera %s)", SHOOT_RPM, storage.getCount(),
                storage.getStatus());
        telemetry.update();
    }

    @Override
    public void start() {
        matchTime.reset();
        follower.follow(Paths.line(start, shootPose).constant(shootPose.heading()));
        flywheels.setOn(true); // spin up while driving
        go(Step.DRIVE_TO_SHOOT);
    }

    @Override
    public void loop() {
        follower.update();
        storage.update();
        flywheels.update();

        Pose p = follower.pose();
        aim.update(System.currentTimeMillis(), p.x(), p.y(), p.heading(), turret.getAngleRad());
        AutoHandoff.save(alliance(), p.x(), p.y(), p.heading(), turret.getAngleDeg());
        // Aim at the CELL the whole time; back to forward once shooting is over.
        turret.aimAt(step == Step.DRIVE_TO_SHOOT || step == Step.SHOOT ? aim.getTurretDeg() : Turret.START_DEG);

        switch (step) {
            case DRIVE_TO_SHOOT:
                if (!follower.isBusy()) {
                    follower.hold(shootPose);
                    emptyFor.reset();
                    go(Step.SHOOT);
                }
                break;

            case SHOOT:
                // Feed only while the shot is ready, so each ball leaves at the same speed and direction.
                boolean ready = flywheels.isAtSpeed() && turret.isOnTarget();
                intake.setPower(ready ? FEED_POWER : 0.0);
                if (storage.getStatus() != StorageCamera.Status.OK || storage.getCount() > 0) emptyFor.reset();

                boolean empty = emptyFor.seconds() > EMPTY_CONFIRM_S;
                boolean timedOut = stepTime.seconds() > SHOOT_TIMEOUT_S;
                boolean late = matchTime.seconds() > LEAVE_BY_S;
                if (empty || timedOut || late) {
                    note = empty ? "storage empty" : timedOut ? "shoot timeout" : "out of time";
                    intake.setPower(0.0);
                    flywheels.setOn(false);
                    if (parkPose != null) {
                        follower.follow(Paths.line(follower.pose(), parkPose).linear(follower.pose(), parkPose));
                        go(Step.PARK);
                    } else {
                        go(Step.DONE);
                    }
                }
                break;

            case PARK:
                if (!follower.isBusy()) {
                    follower.hold(parkPose);
                    go(Step.DONE);
                }
                break;

            case DONE:
                break;
        }

        telemetry.addData("Step", "%s  (%.1f s)  %s", step, matchTime.seconds(), note);
        telemetry.addData("Pose", fmt(p));
        telemetry.addData("Flywheels", "%.0f / %.0f RPM%s", flywheels.getRpm(), flywheels.getTargetRpm(),
                flywheels.isAtSpeed() ? "  READY" : "");
        telemetry.addData("Turret", "%.1f° → %.1f°%s", turret.getAngleDeg(), turret.getTargetDeg(),
                turret.isOnTarget() ? "  on target" : "");
        telemetry.addData("Storage", "%d  (camera %s)", storage.getCount(), storage.getStatus());
        if (parkPose == null) telemetry.addLine("Park not set (PARK_X / PARK_Y): staying put");
        telemetry.update();
    }

    @Override
    public void stop() {
        // Last word for the TeleOp: where the robot and turret are now (the turret floats from here on). The pose is
        // from the last loop, a few ms old; updating the follower here could drive the wheels once more.
        Pose p = follower.pose();
        AutoHandoff.save(alliance(), p.x(), p.y(), p.heading(), turret.getAngleDeg());
        follower.stop();
        flywheels.stop();
        intake.setPower(0.0);
        turret.release();
        storage.close();
    }

    private void go(Step next) {
        step = next;
        stepTime.reset();
    }

    /** A RED field pose, mirrored across the field (x and heading) for BLUE. */
    private Pose pose(double x, double y, double headingDeg) {
        if (alliance() == Cell.Alliance.BLUE) {
            x = 144.0 - x;
            headingDeg = 180.0 - headingDeg;
        }
        return new Pose(x, y, Math.toRadians(headingDeg));
    }

    private static String fmt(Pose p) {
        return String.format(Locale.US, "(%.1f, %.1f) %.0f°", p.x(), p.y(), Math.toDegrees(p.heading()));
    }
}
