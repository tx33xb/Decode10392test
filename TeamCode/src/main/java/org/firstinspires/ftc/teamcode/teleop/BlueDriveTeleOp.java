package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.vision.Cell;

/**
 * Same as {@link DriveTeleOp}, plus turret auto-aim (A) at the BLUE HIVE from the field pose; the Limelight finds the position and fixes drift.
 */
@TeleOp(name = "Drive TeleOp Blue", group = "Competition")
public class BlueDriveTeleOp extends DriveTeleOp {

    @Override
    protected Cell.Alliance targetAlliance() {
        return Cell.Alliance.BLUE;
    }
}
