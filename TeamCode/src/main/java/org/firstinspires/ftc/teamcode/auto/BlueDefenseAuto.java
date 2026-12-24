package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.aiming.FieldPoses;
import org.firstinspires.ftc.teamcode.vision.Cell;

/** {@link LoadingZoneAuto} for the BLUE alliance, driving further (FieldPoses.DEFENSE_DRIVE_IN). */
@Autonomous(name = "Blue Defense", group = "Competition", preselectTeleOp = "Blue Defense Tele")
public class BlueDefenseAuto extends LoadingZoneAuto {

    @Override
    protected Cell.Alliance alliance() {
        return Cell.Alliance.BLUE;
    }

    @Override
    protected double driveIn() {
        return FieldPoses.DEFENSE_DRIVE_IN;
    }
}
