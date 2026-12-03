package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.vision.Cell;

/**
 * Same as {@link DriveTeleOp}, plus turret auto-aim (A) at the RED HIVE from the field pose; the Limelight finds the position and fixes drift.
 */
@TeleOp(name = "Drive TeleOp Red", group = "Competition")
public class RedDriveTeleOp extends DriveTeleOp {

    @Override
    protected Cell.Alliance targetAlliance() {
        return Cell.Alliance.RED;
    }
}
