package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.aiming.FieldPoses;
import org.firstinspires.ftc.teamcode.vision.Cell;

/**
 * Defense bot: driving and intake only (gamepad 1: left stick drive / strafe, right stick turn, R3 reset forward,
 * hold L2 intake in, hold R2 intake out). No shooter, ramp, turret, Limelight or corner reset; none of that hardware
 * is needed. The storage camera is optional (without it the intake is never locked as full). Drive motors up to 90% power, with the same
 * tuned heading / line hold corrections as {@link BlueDriveTeleOp}. Follows
 * {@link org.firstinspires.ftc.teamcode.auto.BlueDefenseAuto}.
 */
@TeleOp(name = "Blue Defense Tele", group = "Competition")
public class BlueDefenseTeleOp extends DriveTeleOp {

    @Override
    protected Cell.Alliance targetAlliance() {
        return Cell.Alliance.BLUE;
    }

    @Override
    protected boolean defense() {
        return true;
    }

    @Override
    protected double maxPower() {
        return 0.9;
    }

    @Override
    protected double autoDriveIn() {
        return FieldPoses.DEFENSE_DRIVE_IN;
    }
}
