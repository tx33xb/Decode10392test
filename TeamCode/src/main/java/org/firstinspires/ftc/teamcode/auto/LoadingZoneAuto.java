package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.aiming.AutoHandoff;
import org.firstinspires.ftc.teamcode.aiming.FieldPoses;
import org.firstinspires.ftc.teamcode.aiming.Turret;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.vision.Cell;

import java.util.Locale;

/**
 * Drive straight forward into the alliance's LOADING ZONE and stop: LEAVE (off the walls) + PARK (partly in the
 * LOADING ZONE). {@link RedLoadingZoneAuto} and {@link BlueLoadingZoneAuto} pick the alliance. Start and end poses
 * and how to place the robot: {@link FieldPoses}. The TeleOp then carries on from where this left the robot and
 * turret ({@link AutoHandoff}).
 */
public abstract class LoadingZoneAuto extends OpMode {

    private Follower follower;
    private Turret turret; // null without a turret motor in the config
    private Pose start, end;
    private boolean done = false;

    /** Alliance this auto plays for. */
    protected abstract Cell.Alliance alliance();

    /** How far to drive forward (in). The defense autos drive further. */
    protected double driveIn() {
        return FieldPoses.DRIVE_IN;
    }

    @Override
    public void init() {
        start = pose(FieldPoses.autoStart(alliance()));
        end = pose(FieldPoses.autoEnd(alliance(), driveIn()));

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        // Turret must point straight forward now; it stays there.
        if (hardwareMap.tryGet(DcMotor.class, Turret.NAME) != null) turret = new Turret(hardwareMap);
    }

    @Override
    public void init_loop() {
        follower.update();
        telemetry.addData("Alliance", alliance());
        telemetry.addLine(alliance() == Cell.Alliance.RED
                ? "Start: back on the FAR wall, facing the audience, right side " + FieldPoses.WALL_GAP_IN + " in off the red wall"
                : "Start: back on the AUDIENCE wall, facing the far side, left side " + FieldPoses.WALL_GAP_IN
                        + " in off the blue wall");
        telemetry.addLine("Turret straight forward.");
        telemetry.addData("Drive", "%.0f in forward, %s -> %s", driveIn(), fmt(start), fmt(end));
        telemetry.update();
    }

    @Override
    public void start() {
        follower.follow(Paths.line(start, end).constant(end.heading()));
    }

    @Override
    public void loop() {
        follower.update();
        if (turret != null) turret.home();
        if (!done && !follower.isBusy()) {
            follower.hold(end);
            done = true;
        }
        Pose p = follower.pose();
        AutoHandoff.save(alliance(), p.x(), p.y(), p.heading(), turretDeg());

        telemetry.addData("Step", done ? "parked" : "driving");
        telemetry.addData("Pose", fmt(p));
        telemetry.update();
    }

    @Override
    public void stop() {
        // Last word for the TeleOp. The pose is from the last loop, a few ms old; updating the follower here could
        // drive the wheels once more.
        Pose p = follower.pose();
        AutoHandoff.save(alliance(), p.x(), p.y(), p.heading(), turretDeg());
        follower.stop();
        if (turret != null) turret.release();
    }

    private double turretDeg() {
        return turret == null ? Turret.START_DEG : turret.getAngleDeg();
    }

    private static Pose pose(double[] p) {
        return new Pose(p[0], p[1], Math.toRadians(p[2]));
    }

    private static String fmt(Pose p) {
        return String.format(Locale.US, "(%.1f, %.1f) %.0f°", p.x(), p.y(), Math.toDegrees(p.heading()));
    }
}
